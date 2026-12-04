#include "meshnav_bringup/mbf_gateway.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "meshnav_bringup/route_geometry.hpp"

namespace meshnav_bringup {
namespace {
    double monotonic() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    bool same_path(const nav_msgs::msg::Path & left, const nav_msgs::msg::Path & right) {
        if (left.header.frame_id != right.header.frame_id || left.poses.size() != right.poses.size()) {
            return false;
        }
        for (std::size_t index = 0; index < left.poses.size(); ++index) {
            if (position_distance(left.poses[index], right.poses[index]) > 1e-3) {
                return false;
            }
        }
        return true;
    }
}  // namespace

MbfGateway::MbfGateway(const rclcpp::Node::SharedPtr & node) : node_(node) {
    goal_topic_ = node_->declare_parameter<std::string>("goal_topic", "/rviz/goal_pose");
    const auto get_path_action = node_->declare_parameter<std::string>(
        "get_path_action", "/move_base_flex/get_path");
    const auto exe_path_action = node_->declare_parameter<std::string>(
        "exe_path_action", "/move_base_flex/exe_path");
    const auto check_service = node_->declare_parameter<std::string>(
        "check_path_service", "/move_base_flex/check_path_cost");
    planner_name_ = node_->declare_parameter<std::string>("planner", "mesh_planner");
    controller_name_ = node_->declare_parameter<std::string>("controller", "mesh_controller");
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
    for (double value : {pose_timeout_, path_progress_window_, action_timeout_,
            replan_patience_, replan_retry_period_, goal_tolerance_}) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument(
                "Frequency must be finite and >= 0; timeouts and progress window > 0");
        }
    }

    planner_ = rclcpp_action::create_client<GetPath>(node_, get_path_action);
    controller_ = rclcpp_action::create_client<ExePath>(node_, exe_path_action);
    path_checker_ = node_->create_client<CheckPath>(check_service);
    status_ = node_->create_publisher<std_msgs::msg::String>(
        "~/status", rclcpp::QoS(1).transient_local());
    goal_subscription_ = node_->create_subscription<Pose>(
        goal_topic_, 1, [this](Pose::ConstSharedPtr pose) {new_goal(*pose);});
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

std::optional<MbfGateway::Pose> MbfGateway::tree_goal() const {
    if (queued_target_) {
        return queued_target_;
    }
    return target_;
}

bool MbfGateway::busy() const {
    return check_busy_ || plan_open_ || pending_sends_ > 0 || !executions_.empty();
}

bool MbfGateway::actions_idle() const {
    return !busy();
}

bool MbfGateway::ensure_target() {
    if (target_) {
        return true;
    }
    if (!queued_target_ || busy() || !planner_->action_server_is_ready() ||
        !controller_->action_server_is_ready()) {
        return false;
    }
    target_ = std::exchange(queued_target_, std::nullopt);
    // 旧请求已结束。旧树在结束前可能还没消费完它们的结果。
    plan_report_.reset();
    exec_report_.reset();
    check_report_ = CheckReport::none;
    plan_count_ = 0;
    active_path_.reset();
    current_pose_.reset();
    path_progress_ = 0;
    has_planned_goal_ = false;
    publish_status("planning", {
        {"x", target_->pose.position.x}, {"y", target_->pose.position.y}});
    return true;
}

void MbfGateway::poll_background() {
    if (replan_deadline_ && monotonic() >= *replan_deadline_) {
        stop("failed", {{"message", "No feasible replacement route within replan_patience"}});
        return;
    }
    if ((check_busy_ || plan_open_ || pending_sends_ > 0) && request_started_ > 0.0 &&
        monotonic() - request_started_ > action_timeout_) {
        stop("failed", {{"message", "Planning or goal acceptance timed out"}});
        request_started_ = monotonic();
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

void MbfGateway::publish_status(const std::string & state, const Json & fields, bool quiet) {
    Json data = {{"state", state}, {"plans", plan_count_}};
    data.update(fields);
    std_msgs::msg::String message;
    message.data = data.dump();
    status_->publish(message);
    if (quiet) {
        RCLCPP_DEBUG(node_->get_logger(), "%s", message.data.c_str());
        return;
    }
    RCLCPP_INFO(node_->get_logger(), "%s", message.data.c_str());
}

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

void MbfGateway::cancel_exec_handle(const ExecHandle::SharedPtr & handle) {
    if (!handle) {
        return;
    }
    try {
        controller_->async_cancel_goal(handle);
    } catch (const std::exception & error) {
        RCLCPP_WARN(node_->get_logger(), "Cancel request failed: %s", error.what());
    }
}

void MbfGateway::stop(const std::string & state, const Json & fields) {
    ++epoch_;
    target_.reset();
    active_path_.reset();
    current_pose_.reset();
    has_planned_goal_ = false;
    replan_deadline_.reset();
    stop_started_ = monotonic();
    stop_state_ = state;
    if (plan_ && plan_->handle) {
        cancel_plan_handle(plan_->handle);
    }
    for (const auto & entry : executions_) {
        cancel_exec_handle(entry.second);
    }
    publish_status(state, fields);
}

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

void MbfGateway::pause_execution(std::uint32_t outcome) {
    const bool repeat = replan_deadline_.has_value();
    if (!replan_deadline_) {
        replan_deadline_ = monotonic() + replan_patience_;
    }
    if (exec_open_ || !executions_.empty()) {
        // 让正在返回的取消结果和当前执行序号错开，避免被当成控制器失败。
        ++sequence_;
        for (const auto & entry : executions_) {
            cancel_exec_handle(entry.second);
        }
    }
    active_path_.reset();
    current_pose_.reset();
    exec_open_ = false;
    exec_report_.reset();
    publish_status("waiting_for_path", {
        {"outcome", outcome},
        {"message", "Planner reported no route; execution paused while replanning"}},
        repeat);
    remember_plan(PlanState::waiting, plan_error(outcome));
}

void MbfGateway::begin_replan(std::uint8_t state, std::uint32_t segment) {
    publish_status("replanning", {
        {"message", "Remaining route is blocked; stopping before replanning"},
        {"check_state", state}, {"blocked_segment", segment}});
    ++sequence_;
    active_path_.reset();
    current_pose_.reset();
    exec_open_ = false;
    replan_deadline_ = monotonic() + replan_patience_;
    for (const auto & entry : executions_) {
        cancel_exec_handle(entry.second);
    }
}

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

void MbfGateway::remember_plan(PlanState state, std::string error) {
    plan_open_ = false;
    plan_report_ = state;
    plan_error_ = std::move(error);
}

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
                remember_plan(PlanState::failed, "rejected");
                if (epoch == epoch_) {
                    stop("failed", {{"message", "Planner rejected goal"}});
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
                stop("failed", {{"message", "Planner returned no result"}});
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
            const bool temporary = result.outcome == GetPath::Result::NO_PATH_FOUND ||
                result.outcome == GetPath::Result::BLOCKED_START ||
                result.outcome == GetPath::Result::BLOCKED_GOAL;
            // 还没有执行过路径时，无路就是这次导航失败。已经在走或已经暂停时，停车并继续规划。
            if (temporary && (active_path_ || replan_deadline_)) {
                pause_execution(result.outcome);
                return;
            }
            stop("failed", {
                {"outcome", result.outcome}, {"message", "Replan failed: " + result.message}});
            remember_plan(PlanState::failed, "planner_failed");
        };
    try {
        planner_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
        stop("failed", {{"message", error.what()}});
        remember_plan(PlanState::failed, "planner_failed");
        return PlanState::failed;
    }
    return PlanState::running;
}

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

void MbfGateway::halt_plan() {
    if (plan_ && plan_->handle) {
        cancel_plan_handle(plan_->handle);
    }
}

MbfGateway::ExecState MbfGateway::start_execution(const Path & path) {
    if (!target_) {
        return ExecState::dropped;
    }
    // 上一条 ExePath 还没被服务器接受时不叠下一条，下个周期再发最新路径。
    if (exec_open_ && pending_sends_ > 0) {
        return ExecState::running;
    }
    if (exec_open_ && active_path_ && same_path(*active_path_, path)) {
        return ExecState::running;
    }
    const bool replacing = exec_open_;
    exec_report_.reset();
    active_path_ = path;
    path_progress_ = 0;
    if (!replacing) {
        current_pose_.reset();
    }
    last_plan_ros_ = node_->now().seconds();
    ++plan_count_;
    exec_sequence_ = ++sequence_;
    ++pending_sends_;
    exec_open_ = true;
    request_started_ = monotonic();
    const auto epoch = epoch_;
    const auto sequence = exec_sequence_;
    ExePath::Goal goal;
    goal.controller = controller_name_;
    goal.path = path;
    rclcpp_action::Client<ExePath>::SendGoalOptions options;
    options.feedback_callback = [this, epoch, sequence](
        ExecHandle::SharedPtr, const std::shared_ptr<const ExePath::Feedback> feedback) {
            if (epoch == epoch_ && sequence == sequence_) {
                current_pose_ = feedback->current_pose;
                pose_deadline_ = monotonic() + pose_timeout_;
            }
        };
    options.goal_response_callback = [this, epoch, sequence](ExecHandle::SharedPtr handle) {
            pending_sends_ = std::max(0, pending_sends_ - 1);
            const bool current = epoch == epoch_ && sequence == sequence_;
            if (!handle) {
                if (sequence == exec_sequence_) {
                    exec_open_ = false;
                }
                if (current) {
                    stop("failed", {{"message", "Controller rejected path"}});
                    exec_report_ = ExecState::failed;
                }
                return;
            }
            executions_[sequence] = handle;
            if (current && !current_pose_) {
                pose_deadline_ = monotonic() + pose_timeout_;
            }
            if (!current) {
                if (sequence == exec_sequence_) {
                    exec_open_ = false;
                }
                cancel_exec_handle(handle);
            }
        };
    options.result_callback = [this, epoch, sequence](const ExecHandle::WrappedResult & wrapped) {
            executions_.erase(sequence);
            // 新路径会让 MBF 中止上一条 ExePath，控制器本身继续跑。这条结果不能当成失败。
            const bool preempted = wrapped.result &&
                wrapped.result->message == "Goal preempted by a new plan";
            if (preempted) {
                return;
            }
            if (sequence == exec_sequence_) {
                exec_open_ = false;
            }
            if (epoch != epoch_ || sequence != sequence_) {
                return;
            }
            if (!wrapped.result) {
                stop("failed", {{"message", "Controller returned no result"}});
                exec_report_ = ExecState::failed;
                return;
            }
            const auto & result = *wrapped.result;
            if (replan_deadline_ && result.outcome == ExePath::Result::CANCELED) {
                return;
            }
            const bool succeeded = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
                result.outcome == ExePath::Result::SUCCESS;
            stop(succeeded ? "succeeded" : "failed", {
                {"outcome", result.outcome}, {"message", result.message},
                {"dist_to_goal", result.dist_to_goal}});
            exec_report_ = succeeded ? ExecState::succeeded : ExecState::failed;
        };
    try {
        controller_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
        pending_sends_ = std::max(0, pending_sends_ - 1);
        exec_open_ = false;
        stop("failed", {{"message", error.what()}});
        exec_report_ = ExecState::failed;
        return ExecState::failed;
    }
    publish_status(
        "following", {{"path_poses", path.poses.size()}, {"path_cost", last_plan_cost_}}, replacing);
    return ExecState::running;
}

MbfGateway::ExecState MbfGateway::poll_execution() {
    if (!exec_report_) {
        return ExecState::running;
    }
    const auto state = *exec_report_;
    exec_report_.reset();
    return state;
}

void MbfGateway::halt_execution() {
    for (const auto & entry : executions_) {
        cancel_exec_handle(entry.second);
    }
}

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
    if (check_busy_ || !active_path_ || pending_sends_ > 0 || planner_frequency_ == 0.0) {
        return CheckState::running;
    }
    const double now = node_->now().seconds();
    if (now - last_plan_ros_ < 1.0 / planner_frequency_) {
        return CheckState::running;
    }
    if (monotonic() > pose_deadline_) {
        check_error_ = "pose_timeout";
        check_report_ = CheckReport::failed;
        stop("failed", {{"message", "No fresh controller pose for route check"}});
        error = check_error_;
        check_report_ = CheckReport::none;
        return CheckState::failed;
    }
    if (!current_pose_) {
        return CheckState::running;
    }
    if (!path_checker_->service_is_ready()) {
        check_error_ = "check_failed";
        stop("failed", {{"message", "Path feasibility service unavailable"}});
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
        check_error_ = "check_failed";
        stop("failed", {{"message", failure.what()}});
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
                check_error_ = "check_failed";
                check_report_ = CheckReport::failed;
                stop("failed", {{"message", std::string("Route check failed: ") + failure.what()}});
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
            check_error_ = "route_unknown";
            check_report_ = CheckReport::failed;
            stop("failed", {{"message", "Route feasibility unknown; navigation stopped"}});
        });
    } catch (const std::exception & failure) {
        check_busy_ = false;
        check_error_ = "check_failed";
        stop("failed", {{"message", std::string("Route check failed: ") + failure.what()}});
        error = check_error_;
        return CheckState::failed;
    }
    return CheckState::running;
}

}  // namespace meshnav_bringup
