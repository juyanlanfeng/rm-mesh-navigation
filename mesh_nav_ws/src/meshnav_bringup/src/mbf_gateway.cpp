#include "meshnav_bringup/mbf_gateway.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <utility>

#include "mbf_utility/navigation_utility.h"
#include "meshnav_bringup/route_geometry.hpp"

namespace meshnav_bringup {
namespace {
    // 单调时钟，单位秒。超时和重试间隔不跟 ROS 仿真时间走。
    double monotonic() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }
}  // namespace

// 读取参数，连上 MBF 的规划和路线检查，并发布空闲状态。
MbfGateway::MbfGateway(const rclcpp::Node::SharedPtr & node) : node_(node) {
    goal_topic_ = node_->declare_parameter<std::string>("goal_topic", "/rviz/goal_pose");
    const auto get_path_action = node_->declare_parameter<std::string>(
        "get_path_action", "/move_base_flex/get_path");
    path_topic_ = node_->declare_parameter<std::string>("path_topic", "/meshnav/global_path");
    recovery_topic_ = node_->declare_parameter<std::string>(
        "recovery_topic", "/sentry_scan/task/recovery_status");
    mission_serial_file_ = node_->declare_parameter<std::string>("mission_serial_file", "");
    if (!mission_serial_file_.empty()) {
        std::ifstream input(mission_serial_file_);
        std::uint64_t saved = 0;
        if (input >> saved) {
            mission_id_ = saved;
        }
        RCLCPP_INFO(node_->get_logger(), "Mission serial: last=%llu file='%s'",
            static_cast<unsigned long long>(mission_id_), mission_serial_file_.c_str());
    }
    global_frame_ = node_->declare_parameter<std::string>("global_frame", global_frame_);
    robot_frame_ = node_->declare_parameter<std::string>("robot_frame", robot_frame_);
    xy_goal_tolerance_ = node_->declare_parameter<double>("xy_goal_tolerance", xy_goal_tolerance_);
    stuck_timeout_ = node_->declare_parameter<double>("stuck_timeout", stuck_timeout_);
    stuck_distance_ = node_->declare_parameter<double>("stuck_distance", stuck_distance_);
    replan_period_ = node_->declare_parameter<double>("replan_period", replan_period_);
    const auto check_service = node_->declare_parameter<std::string>(
        "check_path_service", "/move_base_flex/check_path_cost");
    planner_name_ = node_->declare_parameter<std::string>("planner", "mesh_planner");
    planner_frequency_ = node_->declare_parameter<double>("planner_frequency", 2.0);
    pose_timeout_ = node_->declare_parameter<double>("pose_timeout", 2.0);
    path_progress_window_ = node_->declare_parameter<double>("path_progress_window", 2.0);
    action_timeout_ = node_->declare_parameter<double>("action_timeout", 15.0);
    replan_patience_ = node_->declare_parameter<double>("replan_patience", 15.0);
    replan_retry_period_ = node_->declare_parameter<double>("replan_retry_period", 0.5);
    goal_tolerance_ = node_->declare_parameter<double>("goal_tolerance", 0.05);
    if (!std::isfinite(planner_frequency_) || planner_frequency_ < 0.0) {
        throw std::invalid_argument(
            "Frequency must be finite and >= 0; timeouts and progress window > 0");
    }
    if (!std::isfinite(replan_period_) || replan_period_ < 0.0) {
        throw std::invalid_argument("replan_period must be finite and >= 0 (0 disables periodic replan)");
    }
    for (double value : {pose_timeout_, path_progress_window_, action_timeout_,
            replan_patience_, replan_retry_period_, goal_tolerance_,
            xy_goal_tolerance_, stuck_timeout_, stuck_distance_}) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument(
                "Frequency must be finite and >= 0; timeouts and progress window > 0");
        }
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    planner_ = rclcpp_action::create_client<GetPath>(node_, get_path_action);
    path_checker_ = node_->create_client<CheckPath>(check_service);
    path_publisher_ = node_->create_publisher<ReferencePath>(
        path_topic_, rclcpp::QoS(10));
    // 调试显示：给 RViz 原生 Path 插件用的纯 nav_msgs/Path，内容与本帧 ReferencePath 相同。
    path_view_publisher_ = node_->create_publisher<Path>(
        "~/global_path_view", rclcpp::QoS(10));
    status_ = node_->create_publisher<std_msgs::msg::String>(
        "~/status", rclcpp::QoS(10));
    goal_subscription_ = node_->create_subscription<Pose>(
        goal_topic_, 1, [this](Pose::ConstSharedPtr pose) {new_goal(*pose);});
    recovery_subscription_ = node_->create_subscription<RecoveryStatus>(
        recovery_topic_, rclcpp::QoS(1).reliable().transient_local(),
        [this](RecoveryStatus::SharedPtr msg) {on_recovery_status(msg);});
    cancel_service_ = node_->create_service<std_srvs::srv::Trigger>(
        "~/cancel", [this](
            const std_srvs::srv::Trigger::Request::SharedPtr,
            std_srvs::srv::Trigger::Response::SharedPtr response) {
            queued_target_.reset();
            stop("cancel_requested");
            response->success = true;
            response->message =
                "Cancellation requested; see /meshnav_navigator/status for completion";
        });
    publish_status("idle");
}

// 行为树本周期应使用的目标：优先排队中的新目标，否则用当前任务目标。
std::optional<MbfGateway::Pose> MbfGateway::tree_goal() const {
    if (queued_target_) {
        return queued_target_;
    }
    return target_;
}

// 是否还有未结束的路线检查或规划。
bool MbfGateway::busy() const {
    return check_busy_ || plan_open_;
}

// 旧的 MBF 请求是否都已释放，行为树可以发下一次请求。
bool MbfGateway::actions_idle() const {
    return !busy();
}

// 旧请求结束后，把排队目标提升为当前任务，并发布 planning。
bool MbfGateway::ensure_target() {
    if (target_) {
        return true;
    }
    if (!queued_target_ || busy() || !planner_->action_server_is_ready()) {
        return false;
    }
    target_ = std::exchange(queued_target_, std::nullopt);
    ++mission_id_;
    if (mission_id_ == 0) {
        ++mission_id_;
    }
    persist_mission_id();
    // 旧请求已结束。旧树在结束前可能还没消费完它们的结果。
    plan_report_.reset();
    exec_report_.reset();
    check_report_ = CheckReport::none;
    plan_count_ = 0;
    active_path_.reset();
    current_pose_.reset();
    progress_pose_.reset();
    path_progress_ = 0;
    has_planned_goal_ = false;
    recovery_pending_ = false;
    recovery_id_ = 0;
    publish_status("planning", {
        {"x", target_->pose.position.x}, {"y", target_->pose.position.y},
        {"mission_id", mission_id_}});
    return true;
}

// 每个行为树周期检查重规划时限、请求超时，以及取消是否已经完成。
void MbfGateway::poll_background() {
    if (replan_deadline_ && monotonic() >= *replan_deadline_) {
        stop("failed", {{"message", "No feasible replacement route within replan_patience"}});
        return;
    }
    if ((check_busy_ || plan_open_) && request_started_ > 0.0 &&
        monotonic() - request_started_ > action_timeout_) {
        if (plan_ && plan_->handle) {
            cancel_plan_handle(plan_->handle);
        }
        plan_.reset();
        plan_open_ = false;
        check_busy_ = false;
        request_started_ = monotonic();
        request_replan("planner_failed", "Planning or goal acceptance timed out");
        remember_plan(PlanState::failed, "planner_failed");
        return;
    }
    if (!target_ && !busy()) {
        if (stop_started_) {
            stop_started_.reset();
            if (stop_state_ == "cancel_requested") {
                publish_status("canceled");
            }
        }
        return;
    }
    if (!target_ && busy() && stop_started_ && monotonic() - *stop_started_ > action_timeout_) {
        publish_status("cancel_timeout", {{"message", "Waiting for MBF to finish cancellation"}});
        stop_started_ = monotonic();
    }
}

// 把当前任务状态编成 JSON，发到 ~/status 并写进日志。
void MbfGateway::publish_status(const std::string & state, const Json & fields) {
    Json data = {{"state", state}, {"plans", plan_count_}};
    data.update(fields);
    std_msgs::msg::String message;
    message.data = data.dump();
    status_->publish(message);
    RCLCPP_INFO(node_->get_logger(), "%s", message.data.c_str());
}

// 请求取消一次 GetPath。取消失败只记日志，仍要等结果回调收尾。
void MbfGateway::cancel_plan_handle(const PlanHandle::SharedPtr & handle) {
    if (!handle) {
        return;
    }
    try {
        planner_->async_cancel_goal(handle);
    } catch (const std::exception & error) {
        RCLCPP_WARN(node_->get_logger(), "Cancel request failed: %s", error.what());
    }
}

// 结束当前任务：换 epoch、清目标和路径，并取消还在进行的规划。
void MbfGateway::stop(const std::string & state, const Json & fields) {
    ++epoch_;
    target_.reset();
    active_path_.reset();
    current_pose_.reset();
    progress_pose_.reset();
    has_planned_goal_ = false;
    recovery_pending_ = false;
    recovery_id_ = 0;
    replan_deadline_.reset();
    stop_started_ = monotonic();
    stop_state_ = state;
    if (plan_ && plan_->handle) {
        cancel_plan_handle(plan_->handle);
    }
    publish_status(state, fields);
}

// 接收新目标。非法姿态丢掉；位移小于容差则忽略，否则排队并停掉当前任务。
void MbfGateway::new_goal(const Pose & pose) {
    const auto & quaternion = pose.pose.orientation;
    const double norm = quaternion.x * quaternion.x + quaternion.y * quaternion.y +
        quaternion.z * quaternion.z + quaternion.w * quaternion.w;
    if (pose.header.frame_id.empty() || !std::isfinite(pose.pose.position.x) ||
        !std::isfinite(pose.pose.position.y) || !std::isfinite(pose.pose.position.z) ||
        !std::isfinite(quaternion.x) || !std::isfinite(quaternion.y) ||
        !std::isfinite(quaternion.z) || !std::isfinite(quaternion.w)) {
        RCLCPP_ERROR(node_->get_logger(), "Rejected goal: missing frame or non-finite pose");
        return;
    }
    if (norm < 1e-6) {
        RCLCPP_ERROR(node_->get_logger(), "Rejected goal: zero quaternion");
        return;
    }
    const Pose * reference = queued_target_ ? &*queued_target_ : (target_ ? &*target_ : nullptr);
    if (reference && position_distance(pose, *reference) <= goal_tolerance_) {
        return;
    }
    queued_target_ = pose;
    ++goal_serial_;
    stop("replacing_goal");
}

// 把当前 mission_id 写回持久化文件，重启后延续编号；写失败只记警告，不影响导航。
void MbfGateway::persist_mission_id() {
    if (mission_serial_file_.empty()) {
        return;
    }
    std::ofstream output(mission_serial_file_, std::ios::trunc);
    if (!(output << mission_id_ << '\n')) {
        RCLCPP_WARN(node_->get_logger(), "Failed to persist mission_id to '%s'",
            mission_serial_file_.c_str());
    }
}

// 处理 SCAN 锁存停车后的恢复状态：REQUIRED 触发重规划并标记 RECOVERY，RESUMED 切回 NORMAL，CANCELLED 停止任务。
void MbfGateway::on_recovery_status(const RecoveryStatus::SharedPtr msg) {
    // RecoveryStatus 回传当前 mission_id，先核对编号，再处理状态。
    if (msg->mission_id != mission_id_) {
        RCLCPP_WARN(node_->get_logger(),
            "Ignoring recovery status for stale mission_id=%llu (current=%llu)",
            static_cast<unsigned long long>(msg->mission_id),
            static_cast<unsigned long long>(mission_id_));
        return;
    }
    if (msg->state == RecoveryStatus::REQUIRED) {
        recovery_pending_ = true;
        recovery_id_ = msg->recovery_id;
        publish_status("recovery_requested", {
            {"recovery_id", recovery_id_}, {"reason", msg->reason}});
    } else if (msg->state == RecoveryStatus::RESUMED) {
        if (recovery_pending_ && msg->recovery_id == recovery_id_) {
            recovery_pending_ = false;
            recovery_id_ = 0;
            publish_status("recovery_resumed");
        }
    } else if (msg->state == RecoveryStatus::CANCELLED) {
        const bool was_pending = recovery_pending_;
        recovery_pending_ = false;
        recovery_id_ = 0;
        if (target_ || queued_target_) {
            queued_target_.reset();
            stop("cancel_requested", {{"message", "SCAN cancelled task during recovery wait"}});
        } else if (was_pending) {
            publish_status("recovery_cancelled");
        }
    }
}

// 保留当前目标，清掉正在执行的路径，让行为树重新规划。
void MbfGateway::request_replan(const std::string & error, const std::string & message) {
    exec_error_ = error;
    check_error_ = error;
    active_path_.reset();
    progress_pose_.reset();
    exec_open_ = false;
    if (!replan_deadline_) {
        replan_deadline_ = monotonic() + replan_patience_;
    }
    publish_status("replanning", {{"message", message}});
}

// 剩余路线受阻：换路径序号、丢掉当前路径，并开始计算重规划时限。
void MbfGateway::begin_replan(std::uint8_t state, std::uint32_t segment) {
    publish_status("replanning", {
        {"message", "Remaining route is blocked; replanning"},
        {"check_state", state}, {"blocked_segment", segment}});
    ++sequence_;
    active_path_.reset();
    current_pose_.reset();
    progress_pose_.reset();
    exec_open_ = false;
    replan_deadline_ = monotonic() + replan_patience_;
}

// 把 MBF 规划结果码转换成行为树使用的错误名。
std::string MbfGateway::plan_error(std::uint32_t outcome) {
    if (outcome == GetPath::Result::NO_PATH_FOUND) {
        return "no_path";
    }
    if (outcome == GetPath::Result::BLOCKED_START) {
        return "blocked_start";
    }
    if (outcome == GetPath::Result::BLOCKED_GOAL) {
        return "blocked_goal";
    }
    return "planner_failed";
}

// 记下一次规划的最终状态，供下一次 poll_plan 取走。
void MbfGateway::remember_plan(PlanState state, std::string error) {
    plan_open_ = false;
    plan_report_ = state;
    plan_error_ = std::move(error);
}

// 向 MBF 发送一次 GetPath。已有规划在途或服务未就绪时不重复发送。
MbfGateway::PlanState MbfGateway::start_plan() {
    if (plan_open_) {
        return PlanState::running;
    }
    if (!target_ || !planner_->action_server_is_ready()) {
        return PlanState::running;
    }
    GetPath::Goal goal;
    goal.target_pose = *target_;
    goal.target_pose.header.stamp = node_->now();
    goal.use_start_pose = false;
    goal.planner = planner_name_;
    plan_report_.reset();
    plan_open_ = true;
    request_started_ = monotonic();
    const auto epoch = epoch_;
    plan_.emplace();
    plan_->epoch = epoch;
    rclcpp_action::Client<GetPath>::SendGoalOptions options;
    options.goal_response_callback = [this, epoch](PlanHandle::SharedPtr handle) {
            const bool current = plan_ && plan_->epoch == epoch;
            if (!current) {
                if (handle) {
                    cancel_plan_handle(handle);
                }
                return;
            }
            if (!handle) {
                remember_plan(PlanState::failed, "planner_failed");
                if (epoch == epoch_) {
                    request_replan("planner_failed", "Planner rejected goal");
                }
                return;
            }
            plan_->handle = handle;
            if (epoch != epoch_) {
                cancel_plan_handle(handle);
            }
        };
    options.result_callback = [this, epoch](const PlanHandle::WrappedResult & wrapped) {
            const bool current = plan_ && plan_->epoch == epoch;
            if (!current) {
                return;
            }
            plan_->handle.reset();
            if (epoch != epoch_) {
                remember_plan(
                    PlanState::dropped,
                    stop_state_ == "cancel_requested" ? "cancel_requested" :
                    stop_state_ == "failed" ? "already_failed" : "goal_changed");
                return;
            }
            if (!wrapped.result) {
                request_replan("planner_failed", "Planner returned no result");
                remember_plan(PlanState::failed, "planner_failed");
                return;
            }
            const auto & result = *wrapped.result;
            if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
                result.outcome == GetPath::Result::SUCCESS && !result.path.poses.empty()) {
                plan_path_ = result.path;
                planned_goal_ = target_ ? *target_ : result.path.poses.back();
                has_planned_goal_ = true;
                followed_serial_ = goal_serial_;
                last_plan_cost_ = result.cost;
                replan_deadline_.reset();
                remember_plan(PlanState::succeeded, {});
                return;
            }
            if (replan_deadline_ && (result.outcome == GetPath::Result::NO_PATH_FOUND ||
                result.outcome == GetPath::Result::BLOCKED_START ||
                result.outcome == GetPath::Result::BLOCKED_GOAL)) {
                publish_status("waiting_for_path", {
                    {"outcome", result.outcome},
                    {"message", "Stopped; waiting for a feasible replacement route"}});
                remember_plan(PlanState::waiting, plan_error(result.outcome));
                return;
            }
            request_replan("planner_failed", "Replan failed: " + result.message);
            remember_plan(PlanState::failed, "planner_failed");
        };
    try {
        planner_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
        request_replan("planner_failed", error.what());
        remember_plan(PlanState::failed, "planner_failed");
        return PlanState::failed;
    }
    return PlanState::running;
}

// 取走最近一次规划结果。成功时把路径写进 path；没有结果则仍为 running。
MbfGateway::PlanState MbfGateway::poll_plan(Path & path) {
    if (!plan_report_) {
        return PlanState::running;
    }
    const auto state = *plan_report_;
    plan_report_.reset();
    if (state == PlanState::succeeded) {
        path = plan_path_;
    }
    return state;
}

// 行为树停止规划节点时，取消尚未完成的 GetPath。
void MbfGateway::halt_plan() {
    if (plan_ && plan_->handle) {
        cancel_plan_handle(plan_->handle);
    }
}

// 用 MBF 的 TF 查询把车体变到全局坐标系。查询成功会刷新位姿超时。
bool MbfGateway::update_robot_pose() {
    if (!tf_buffer_) {
        return false;
    }
    Pose pose;
    if (!mbf_utility::getRobotPose(
            node_, *tf_buffer_, robot_frame_, global_frame_,
            rclcpp::Duration::from_seconds(0.05), pose)) {
        return false;
    }
    current_pose_ = pose;
    pose_deadline_ = monotonic() + pose_timeout_;
    if (!progress_pose_ || mbf_utility::distance(*progress_pose_, pose) >= stuck_distance_) {
        progress_pose_ = pose;
        progress_stamp_ = monotonic();
    }
    return true;
}

// 车体到已发布全局路径终点的距离小于 xy_goal_tolerance。
bool MbfGateway::goal_reached() const {
    if (!current_pose_ || !active_path_ || active_path_->poses.empty()) {
        return false;
    }
    return mbf_utility::distance(*current_pose_, active_path_->poses.back()) <= xy_goal_tolerance_;
}

// 在 stuck_timeout 内位移没有超过 stuck_distance。
bool MbfGateway::is_stuck() const {
    return progress_pose_ && monotonic() - progress_stamp_ > stuck_timeout_;
}

// 发布全局路径给局部规划器，并保持 running，好让路线检查和换路继续。
MbfGateway::ExecState MbfGateway::start_execution(const Path & path) {
    if (!target_) {
        return ExecState::dropped;
    }
    if (path.poses.empty()) {
        request_replan("planner_failed", "Refusing to publish an empty global path");
        return ExecState::failed;
    }
    Path message = path;
    message.header.stamp = node_->now();
    for (auto & pose : message.poses) {
        if (pose.header.stamp.sec == 0 && pose.header.stamp.nanosec == 0) {
            pose.header.stamp = message.header.stamp;
        }
    }
    ReferencePath envelope;
    envelope.mission_id = mission_id_;
    envelope.type = recovery_pending_ ? ReferencePath::RECOVERY : ReferencePath::NORMAL;
    envelope.recovery_id = recovery_pending_ ? recovery_id_ : 0;
    envelope.path = message;
    path_publisher_->publish(envelope);
    path_view_publisher_->publish(message);
    active_path_ = message;
    last_publish_stamp_ = monotonic();
    path_progress_ = 0;
    progress_pose_.reset();
    progress_stamp_ = monotonic();
    pose_deadline_ = monotonic() + pose_timeout_;
    exec_error_.clear();
    exec_report_.reset();
    ++plan_count_;
    exec_sequence_ = ++sequence_;
    exec_open_ = true;
    last_plan_ros_ = node_->now().seconds();
    publish_status("path_published", {
        {"path_poses", message.poses.size()},
        {"path_cost", last_plan_cost_},
        {"path_topic", path_topic_},
        {"mission_id", mission_id_},
        {"reference_type", recovery_pending_ ? "RECOVERY" : "NORMAL"},
        {"recovery_id", recovery_pending_ ? recovery_id_ : 0}});
    return ExecState::running;
}

// 用 MBF 位姿判断到点或卡住。路径刚发出时保持 running。
MbfGateway::ExecState MbfGateway::poll_execution() {
    if (exec_report_) {
        const auto state = *exec_report_;
        exec_report_.reset();
        return state;
    }
    if (!exec_open_ || !active_path_) {
        return ExecState::running;
    }
    if (!update_robot_pose()) {
        if (pose_deadline_ > 0.0 && monotonic() > pose_deadline_) {
            request_replan("pose_timeout", "No fresh robot pose from MBF TF");
            return ExecState::failed;
        }
        return ExecState::running;
    }
    if (goal_reached()) {
        exec_error_.clear();
        stop("succeeded", {{"message", "Reached the end of the global path"}});
        return ExecState::succeeded;
    }
    // SCAN 要求恢复：立即重规划，并以 RECOVERY / recovery_id 发布候选路径。
    if (recovery_pending_) {
        request_replan("recovery_required", "SCAN requested recovery route; replanning");
        return ExecState::failed;
    }
    // 周期性硬重规划：距上次发布满 replan_period 就从当前位姿重新规划并发新路径。
    if (replan_period_ > 0.0 && monotonic() - last_publish_stamp_ >= replan_period_) {
        request_replan("periodic_replan", "Periodic replan interval reached");
        return ExecState::failed;
    }
    if (is_stuck()) {
        request_replan("stuck", "Robot pose is not progressing; replanning");
        return ExecState::failed;
    }
    return ExecState::running;
}

// 行为树停止跟随时，结束这条已发布路径的进度监测。
void MbfGateway::halt_execution() {
    exec_open_ = false;
}

// 按检查频率查看剩余路线。畅通保持 running；受阻、超时或服务失败写入 error。
MbfGateway::CheckState MbfGateway::poll_route(const Path & path, std::string & error) {
    if (check_report_ == CheckReport::blocked) {
        check_report_ = CheckReport::none;
        error = check_error_;
        return CheckState::blocked;
    }
    if (check_report_ == CheckReport::failed) {
        check_report_ = CheckReport::none;
        error = check_error_;
        return CheckState::failed;
    }
    if (check_busy_ || !active_path_ || planner_frequency_ == 0.0) {
        return CheckState::running;
    }
    update_robot_pose();
    const double now = node_->now().seconds();
    if (now - last_plan_ros_ < 1.0 / planner_frequency_) {
        return CheckState::running;
    }
    if (pose_deadline_ > 0.0 && monotonic() > pose_deadline_ && !current_pose_) {
        request_replan("pose_timeout", "No fresh robot pose for route check");
        error = check_error_;
        return CheckState::failed;
    }
    if (!current_pose_) {
        return CheckState::running;
    }
    if (!path_checker_->service_is_ready()) {
        request_replan("check_failed", "Path feasibility service unavailable");
        error = check_error_;
        return CheckState::failed;
    }
    auto request = std::make_shared<CheckPath::Request>();
    try {
        auto remaining = remaining_path(
            active_path_ ? *active_path_ : path, *current_pose_, path_progress_, path_progress_window_);
        request->path = std::move(remaining.first);
        path_progress_ = remaining.second;
    } catch (const std::invalid_argument & failure) {
        request_replan("check_failed", failure.what());
        error = check_error_;
        return CheckState::failed;
    }
    request->path_cells_only = true;
    request->costmap = CheckPath::Request::GLOBAL_COSTMAP;
    request->return_on = CheckPath::Response::LETHAL;
    check_busy_ = true;
    request_started_ = monotonic();
    last_plan_ros_ = now;
    const auto epoch = epoch_;
    try {
        path_checker_->async_send_request(request, [this, epoch](rclcpp::Client<CheckPath>::SharedFuture future) {
            check_busy_ = false;
            if (epoch != epoch_) {
                return;
            }
            CheckPath::Response::SharedPtr response;
            try {
                response = future.get();
            } catch (const std::exception & failure) {
                check_report_ = CheckReport::failed;
                request_replan("check_failed", std::string("Route check failed: ") + failure.what());
                return;
            }
            if (response->state == CheckPath::Response::FREE) {
                return;
            }
            if (response->state == CheckPath::Response::LETHAL ||
                response->state == CheckPath::Response::OUTSIDE) {
                check_error_ = response->state == CheckPath::Response::LETHAL ?
                    "route_blocked" : "route_outside";
                check_report_ = CheckReport::blocked;
                begin_replan(response->state, response->last_checked);
                return;
            }
            check_report_ = CheckReport::failed;
            request_replan("route_unknown", "Route feasibility unknown; replanning");
        });
    } catch (const std::exception & failure) {
        check_busy_ = false;
        request_replan("check_failed", std::string("Route check failed: ") + failure.what());
        error = check_error_;
        return CheckState::failed;
    }
    return CheckState::running;
}

}  // namespace meshnav_bringup
