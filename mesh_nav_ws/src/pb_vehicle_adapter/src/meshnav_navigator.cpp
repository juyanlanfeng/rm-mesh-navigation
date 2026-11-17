// meshnav_navigator.py 的 C++ 等价实现。
// 单线程回调；旧路可通行时继续执行，确认受阻后取消旧执行，再规划新路。
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

#include <nlohmann/json.hpp>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mbf_msgs/action/exe_path.hpp"
#include "mbf_msgs/action/get_path.hpp"
#include "mbf_msgs/srv/check_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace pb_vehicle_adapter
{
using Pose = geometry_msgs::msg::PoseStamped;
using Path = nav_msgs::msg::Path;
using GetPath = mbf_msgs::action::GetPath;
using ExePath = mbf_msgs::action::ExePath;
using CheckPath = mbf_msgs::srv::CheckPath;
using Json = nlohmann::ordered_json;

double monotonic()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// 构造“当前位置 → 旧路连接点 → 剩余路线”，不修改控制器使用的原路径。
std::pair<Path, std::size_t> remaining_path(
  const Path & path, const Pose & current, std::size_t progress, double window)
{
  if (path.poses.empty() || current.header.frame_id != path.header.frame_id) {
    throw std::invalid_argument("Cannot check route: empty path or mismatched feedback frame");
  }
  if (progress >= path.poses.size()) {
    throw std::invalid_argument("Cannot check route: invalid path progress");
  }
  auto xyz = [](const Pose & pose) {
      const auto & p = pose.pose.position;
      return std::array<double, 3>{p.x, p.y, p.z};
    };
  const auto position = xyz(current);
  double best_error = std::numeric_limits<double>::infinity();
  std::size_t best_index = progress;
  Pose join = path.poses[progress];
  double distance = 0.0;
  for (std::size_t i = progress; i + 1 < path.poses.size(); ++i) {
    const auto a = xyz(path.poses[i]);
    const auto b = xyz(path.poses[i + 1]);
    std::array<double, 3> delta{}, point{};
    double length2 = 0.0;
    double dot = 0.0;
    for (std::size_t j = 0; j < 3; ++j) {
      delta[j] = b[j] - a[j];
      length2 += delta[j] * delta[j];
      dot += (position[j] - a[j]) * delta[j];
    }
    const double t = length2 > 0.0 ? std::clamp(dot / length2, 0.0, 1.0) : 0.0;
    double error = 0.0;
    for (std::size_t j = 0; j < 3; ++j) {
      point[j] = a[j] + t * delta[j];
      error += (position[j] - point[j]) * (position[j] - point[j]);
    }
    if (error < best_error) {
      best_error = error;
      best_index = i;
      join = path.poses[i];
      join.pose.position.x = point[0];
      join.pose.position.y = point[1];
      join.pose.position.z = point[2];
    }
    distance += std::sqrt(length2);
    if (distance >= window) {
      break;
    }
  }
  Path result;
  result.header = path.header;
  result.poses = {current, join};
  result.poses.insert(
    result.poses.end(), path.poses.begin() + best_index + 1, path.poses.end());
  return {std::move(result), best_index};
}

class MeshnavNavigator : public rclcpp::Node
{
public:
  explicit MeshnavNavigator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("meshnav_navigator", options)
  {
    const auto goal_topic = declare_parameter("goal_topic", "/rviz/goal_pose");
    const auto get_path_action = declare_parameter("get_path_action", "/move_base_flex/get_path");
    const auto exe_path_action = declare_parameter("exe_path_action", "/move_base_flex/exe_path");
    planner_name_ = declare_parameter("planner", "mesh_planner");
    controller_name_ = declare_parameter("controller", "mesh_controller");
    planner_frequency_ = declare_parameter("planner_frequency", 2.0);
    const auto check_service = declare_parameter(
      "check_path_service", "/move_base_flex/check_path_cost");
    pose_timeout_ = declare_parameter("pose_timeout", 2.0);
    path_progress_window_ = declare_parameter("path_progress_window", 2.0);
    action_timeout_ = declare_parameter("action_timeout", 15.0);
    replan_patience_ = declare_parameter("replan_patience", 15.0);
    replan_retry_period_ = declare_parameter("replan_retry_period", 0.5);
    if (!std::isfinite(planner_frequency_) || planner_frequency_ < 0.0) {
      throw std::invalid_argument("Frequency must be finite and >= 0; timeouts and progress window > 0");
    }
    for (double value : {action_timeout_, pose_timeout_, path_progress_window_,
        replan_patience_, replan_retry_period_})
    {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("Frequency must be finite and >= 0; timeouts and progress window > 0");
      }
    }
    planner_ = rclcpp_action::create_client<GetPath>(this, get_path_action);
    controller_ = rclcpp_action::create_client<ExePath>(this, exe_path_action);
    path_checker_ = create_client<CheckPath>(check_service);
    status_ = create_publisher<std_msgs::msg::String>(
      "~/status", rclcpp::QoS(1).transient_local());
    goal_subscription_ = create_subscription<Pose>(
      goal_topic, 1, [this](Pose::ConstSharedPtr pose) {new_goal(*pose);});
    cancel_service_ = create_service<std_srvs::srv::Trigger>(
      "~/cancel", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response)
      {
        queued_target_.reset();
        stop("cancel_requested");
        response->success = true;
        response->message =
          "Cancellation requested; see /meshnav_navigator/status for completion";
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
    publish_status("idle");
  }

private:
  using PlanHandle = rclcpp_action::ClientGoalHandle<GetPath>;
  using ExecutionHandle = rclcpp_action::ClientGoalHandle<ExePath>;

  void publish_status(const std::string & state, const Json & fields = Json::object())
  {
    Json data = {{"state", state}, {"plans", plan_count_}};
    data.update(fields);
    std_msgs::msg::String message;
    message.data = data.dump(-1, ' ', false);
    status_->publish(message);
    RCLCPP_INFO(get_logger(), "%s", message.data.c_str());
  }

  template<typename Action>
  void cancel_handle(
    const typename rclcpp_action::Client<Action>::SharedPtr & client,
    const typename rclcpp_action::ClientGoalHandle<Action>::SharedPtr & handle)
  {
    if (handle) {
      try {
        client->async_cancel_goal(handle);
      } catch (const std::exception & error) {
        // 取消请求异常不能被当作取消完成；仍等待执行结果清理句柄。
        RCLCPP_WARN(get_logger(), "Cancel request failed: %s", error.what());
      }
    }
  }

  void stop(const std::string & state, const Json & fields = Json::object())
  {
    ++epoch_;
    target_.reset();
    active_path_.reset();
    current_pose_.reset();
    waiting_for_replan_stop_ = false;
    replan_deadline_.reset();
    retry_plan_at_ = 0.0;
    stop_started_ = monotonic();
    stop_state_ = state;
    cancel_handle<GetPath>(planner_, plan_handle_);
    for (const auto & entry : executions_) {
      cancel_handle<ExePath>(controller_, entry.second);
    }
    publish_status(state, fields);
  }

  void new_goal(const Pose & pose)
  {
    const auto & p = pose.pose.position;
    const auto & q = pose.pose.orientation;
    const std::array<double, 7> values{p.x, p.y, p.z, q.x, q.y, q.z, q.w};
    if (pose.header.frame_id.empty() || !std::all_of(
        values.begin(), values.end(), [](double v) {return std::isfinite(v);}))
    {
      RCLCPP_ERROR(get_logger(), "Rejected goal: missing frame or non-finite pose");
      return;
    }
    if (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w < 1e-6) {
      RCLCPP_ERROR(get_logger(), "Rejected goal: zero quaternion");
      return;
    }
    queued_target_ = pose;
    stop("replacing_goal");
  }

  void tick()
  {
    const bool busy = check_busy_ || plan_busy_ || pending_sends_ || !executions_.empty();
    if (!target_) {
      if (busy) {
        if (stop_started_ && monotonic() - *stop_started_ > action_timeout_) {
          publish_status("cancel_timeout", {{"message", "Waiting for MBF to finish cancellation"}});
          stop_started_ = monotonic();
        }
        return;
      }
      if (stop_started_) {
        stop_started_.reset();
        if (stop_state_ == "cancel_requested") {
          publish_status("canceled");
        }
      }
      if (!queued_target_ || !planner_->action_server_is_ready() ||
        !controller_->action_server_is_ready())
      {
        return;
      }
      target_ = std::exchange(queued_target_, std::nullopt);
      distance_ = std::numeric_limits<double>::infinity();
      plan_count_ = 0;
      publish_status("planning", {
        {"x", target_->pose.position.x}, {"y", target_->pose.position.y}});
    }
    if (replan_deadline_ && monotonic() >= *replan_deadline_) {
      stop("failed", {{"message", "No feasible replacement route within replan_patience"}});
      return;
    }
    if (waiting_for_replan_stop_) {
      if (!executions_.empty() || pending_sends_) {
        return;
      }
      waiting_for_replan_stop_ = false;
    }
    if (monotonic() < retry_plan_at_) {
      return;
    }
    if (check_busy_ || plan_busy_ || pending_sends_) {
      if (monotonic() - request_started_ > action_timeout_) {
        stop("failed", {{"message", "Planning or goal acceptance timed out"}});
      }
      return;
    }
    const double now = get_clock()->now().seconds();
    if (!active_path_) {
      retry_plan_at_ = 0.0;
      request_plan(now);
      return;
    }
    if (plan_count_ && (planner_frequency_ == 0.0 ||
      now - last_plan_ < 1.0 / planner_frequency_))
    {
      return;
    }
    last_plan_ = now;
    check_path();
  }

  void check_path()
  {
    if (!current_pose_ || monotonic() - pose_received_ > pose_timeout_) {
      stop("failed", {{"message", "No fresh controller pose for route check"}});
      return;
    }
    if (!path_checker_->service_is_ready()) {
      stop("failed", {{"message", "Path feasibility service unavailable"}});
      return;
    }
    auto request = std::make_shared<CheckPath::Request>();
    try {
      auto remaining = remaining_path(
        *active_path_, *current_pose_, path_progress_, path_progress_window_);
      request->path = std::move(remaining.first);
      path_progress_ = remaining.second;
    } catch (const std::invalid_argument & error) {
      stop("failed", {{"message", error.what()}});
      return;
    }
    request->path_cells_only = true;
    request->costmap = CheckPath::Request::GLOBAL_COSTMAP;
    request->return_on = CheckPath::Response::LETHAL;
    check_busy_ = true;
    request_started_ = monotonic();
    const auto epoch = epoch_;
    try {
      path_checker_->async_send_request(request,
        [this, epoch](rclcpp::Client<CheckPath>::SharedFuture future) {
          path_checked(future, epoch);
        });
    } catch (const std::exception & error) {
      check_busy_ = false;
      stop("failed", {{"message", std::string("Route check failed: ") + error.what()}});
    }
  }

  void path_checked(rclcpp::Client<CheckPath>::SharedFuture future, std::uint64_t epoch)
  {
    check_busy_ = false;
    if (epoch != epoch_) {
      return;
    }
    CheckPath::Response::SharedPtr response;
    try {
      response = future.get();
    } catch (const std::exception & error) {
      stop("failed", {{"message", std::string("Route check failed: ") + error.what()}});
      return;
    }
    const auto state = response->state;
    if (state == CheckPath::Response::FREE) {
      return;
    }
    if (state != CheckPath::Response::LETHAL && state != CheckPath::Response::OUTSIDE) {
      stop("failed", {{"message", "Route feasibility unknown; navigation stopped"}});
      return;
    }
    publish_status("replanning", {
      {"message", "Remaining route is blocked; stopping before replanning"},
      {"check_state", state}, {"blocked_segment", response->last_checked}});
    ++sequence_;
    active_path_.reset();
    waiting_for_replan_stop_ = true;
    replan_deadline_ = monotonic() + replan_patience_;
    retry_plan_at_ = 0.0;
    for (const auto & entry : executions_) {
      cancel_handle<ExePath>(controller_, entry.second);
    }
  }

  void request_plan(double now)
  {
    GetPath::Goal goal;
    goal.target_pose = *target_;
    goal.target_pose.header.stamp = get_clock()->now();
    goal.use_start_pose = false;
    goal.planner = planner_name_;
    plan_busy_ = true;
    last_plan_ = now;
    request_started_ = monotonic();
    const auto epoch = epoch_;
    rclcpp_action::Client<GetPath>::SendGoalOptions options;
    options.goal_response_callback = [this, epoch](PlanHandle::SharedPtr handle) {
        plan_accepted(handle, epoch);
      };
    options.result_callback = [this, epoch](const PlanHandle::WrappedResult & result) {
        plan_done(result, epoch);
      };
    try {
      planner_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
      plan_busy_ = false;
      stop("failed", {{"message", error.what()}});
    }
  }

  void plan_accepted(const PlanHandle::SharedPtr & handle, std::uint64_t epoch)
  {
    if (!handle) {
      plan_busy_ = false;
      if (epoch == epoch_) {
        stop("failed", {{"message", "Planner rejected goal"}});
      }
      return;
    }
    plan_handle_ = handle;
    if (epoch != epoch_) {
      cancel_handle<GetPath>(planner_, handle);
    }
  }

  void plan_done(const PlanHandle::WrappedResult & wrapped, std::uint64_t epoch)
  {
    plan_busy_ = false;
    plan_handle_.reset();
    if (epoch != epoch_) {
      return;
    }
    if (!wrapped.result) {
      stop("failed", {{"message", "Planner returned no result"}});
      return;
    }
    adopt_plan(wrapped, epoch);
  }

  void adopt_plan(const PlanHandle::WrappedResult & wrapped, std::uint64_t epoch)
  {
    const auto & result = *wrapped.result;
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED ||
      result.outcome != GetPath::Result::SUCCESS || result.path.poses.empty())
    {
      if (replan_deadline_ && (result.outcome == GetPath::Result::NO_PATH_FOUND ||
        result.outcome == GetPath::Result::BLOCKED_START ||
        result.outcome == GetPath::Result::BLOCKED_GOAL))
      {
        retry_plan_at_ = monotonic() + replan_retry_period_;
        publish_status("waiting_for_path", {
          {"outcome", result.outcome},
          {"message", "Stopped; waiting for a feasible replacement route"}});
        return;
      }
      stop("failed", {{"outcome", result.outcome}, {"message", "Replan failed: " + result.message}});
      return;
    }
    replan_deadline_.reset();
    retry_plan_at_ = 0.0;
    active_path_ = result.path;
    last_plan_ = get_clock()->now().seconds();
    path_progress_ = 0;
    ++plan_count_;
    const auto sequence = ++sequence_;
    ExePath::Goal goal;
    goal.controller = controller_name_;
    goal.path = result.path;
    ++pending_sends_;
    request_started_ = monotonic();
    rclcpp_action::Client<ExePath>::SendGoalOptions options;
    options.feedback_callback = [this, epoch, sequence](
      ExecutionHandle::SharedPtr, const std::shared_ptr<const ExePath::Feedback> message)
      {
        feedback(*message, epoch, sequence);
      };
    options.goal_response_callback = [this, epoch, sequence](ExecutionHandle::SharedPtr handle) {
        execution_accepted(handle, epoch, sequence);
      };
    options.result_callback = [this, epoch, sequence](const ExecutionHandle::WrappedResult & result) {
        execution_done(result, epoch, sequence);
      };
    try {
      controller_->async_send_goal(goal, options);
    } catch (const std::exception & error) {
      --pending_sends_;
      stop("failed", {{"message", error.what()}});
      return;
    }
    publish_status("following", {
      {"path_poses", result.path.poses.size()}, {"path_cost", result.cost}});
  }

  void feedback(const ExePath::Feedback & message, std::uint64_t epoch, std::uint64_t sequence)
  {
    if (epoch == epoch_ && sequence == sequence_) {
      distance_ = message.dist_to_goal;
      current_pose_ = message.current_pose;
      pose_received_ = monotonic();
    }
  }

  void execution_accepted(
    const ExecutionHandle::SharedPtr & handle, std::uint64_t epoch, std::uint64_t sequence)
  {
    --pending_sends_;
    if (!handle) {
      if (epoch == epoch_) {
        stop("failed", {{"message", "Controller rejected path"}});
      }
      return;
    }
    executions_[sequence] = handle;
    if (epoch != epoch_ || sequence != sequence_) {
      cancel_handle<ExePath>(controller_, handle);
    }
  }

  void execution_done(
    const ExecutionHandle::WrappedResult & wrapped, std::uint64_t epoch, std::uint64_t sequence)
  {
    executions_.erase(sequence);
    if (epoch != epoch_ || sequence != sequence_) {
      return;
    }
    if (!wrapped.result) {
      stop("failed", {{"message", "Controller returned no result"}});
      return;
    }
    const auto & result = *wrapped.result;
    const bool succeeded = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
      result.outcome == ExePath::Result::SUCCESS;
    stop(succeeded ? "succeeded" : "failed", {
      {"outcome", result.outcome}, {"message", result.message},
      {"dist_to_goal", result.dist_to_goal}});
  }

  std::string planner_name_, controller_name_;
  double planner_frequency_, pose_timeout_, path_progress_window_;
  double action_timeout_, replan_patience_, replan_retry_period_;
  bool check_busy_{false}, plan_busy_{false}, waiting_for_replan_stop_{false};
  std::optional<Path> active_path_;
  std::optional<Pose> current_pose_, target_, queued_target_;
  double pose_received_{0.0};
  std::size_t path_progress_{0};
  std::uint64_t epoch_{0}, sequence_{0};
  std::unordered_map<std::uint64_t, ExecutionHandle::SharedPtr> executions_;
  int pending_sends_{0}, plan_count_{0};
  PlanHandle::SharedPtr plan_handle_;
  double distance_{std::numeric_limits<double>::infinity()};
  double last_plan_{0.0}, request_started_{0.0}, retry_plan_at_{0.0};
  std::optional<double> stop_started_, replan_deadline_;
  std::string stop_state_;
  rclcpp_action::Client<GetPath>::SharedPtr planner_;
  rclcpp_action::Client<ExePath>::SharedPtr controller_;
  rclcpp::Client<CheckPath>::SharedPtr path_checker_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<Pose>::SharedPtr goal_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace pb_vehicle_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    // 与 rclpy.spin(node) 一样，使用单线程执行器处理所有回调。
    rclcpp::spin(std::make_shared<pb_vehicle_adapter::MeshnavNavigator>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("meshnav_navigator"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
