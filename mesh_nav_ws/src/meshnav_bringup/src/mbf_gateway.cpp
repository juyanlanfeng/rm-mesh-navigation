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
}  // namespace

MbfGateway::MbfGateway(const rclcpp::Node::SharedPtr & node) : node_(node) {
    goal_topic_ = node_->declare_parameter<std::string>("goal_topic", "/rviz/goal_pose");
    const auto get_path_action = node_->declare_parameter<std::string>(
        "get_path_action", "/move_base_flex/get_path");
    const auto exe_path_action = node_->declare_parameter<std::string>(
        "exe_path_action", "/move_base_flex/exe_path");
    const auto check_service = node_->declare_parameter<std::string>(
        "check_path_service", "/move_base_flex/check_path_cost");
    scan_path_topic_ = node_->declare_parameter<std::string>(
        "scan_path_topic", "/sentry_scan/task/path_in");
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
    scan_path_ = node_->create_publisher<Path>(scan_path_topic_, 10);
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

void MbfGateway::publish_status(const std::string & state, const Json & fields) {
    Json data = {{"state", state}, {"plans", plan_count_}};
    data.update(fields);
    std_msgs::msg::String message;
    message.data = data.dump();
    status_->publish(message);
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

void MbfGateway::publish_scan_path(const Path & path) {
    Path message = path;
    const auto stamp = node_->now();
    message.header.stamp = stamp;
    if (message.header.frame_id.empty()) {
        message.header.frame_id = "map";
    }
    for (auto & pose : message.poses) {
        if (pose.header.frame_id.empty()) {
            pose.header.frame_id = message.header.frame_id;
        }
        pose.header.stamp = stamp;
    }
    scan_path_->publish(message);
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
                publish_scan_path(plan_path_);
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
    if (exec_open_) {
        return ExecState::running;
    }
    if (!target_) {
        return ExecState::dropped;
    }
    exec_report_.reset();
    active_path_ = path;
    path_progress_ = 0;
    current_pose_.reset();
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
    publish_status("following", {{"path_poses", path.poses.size()}, {"path_cost", last_plan_cost_}});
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
