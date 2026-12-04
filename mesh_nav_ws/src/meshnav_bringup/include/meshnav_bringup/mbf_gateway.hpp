#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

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

namespace meshnav_bringup {

// MBF 的 action / service 句柄和迟到回调。行为树节点只发起请求并查看结果。
class MbfGateway {
public:
    using Pose = geometry_msgs::msg::PoseStamped;
    using Path = nav_msgs::msg::Path;
    using GetPath = mbf_msgs::action::GetPath;
    using ExePath = mbf_msgs::action::ExePath;
    using CheckPath = mbf_msgs::srv::CheckPath;

    enum class PlanState { running, succeeded, waiting, failed, dropped };
    enum class ExecState { running, succeeded, failed, dropped };
    enum class CheckState { running, blocked, failed };

    explicit MbfGateway(const rclcpp::Node::SharedPtr & node);

    double planner_frequency() const {return planner_frequency_;}
    double replan_patience() const {return replan_patience_;}
    double replan_retry_period() const {return replan_retry_period_;}
    double goal_tolerance() const {return goal_tolerance_;}
    const std::string & planner_name() const {return planner_name_;}
    const std::string & controller_name() const {return controller_name_;}

    std::optional<Pose> tree_goal() const;
    bool has_queued_goal() const {return queued_target_.has_value();}
    bool task_active() const {return target_.has_value();}
    bool replan_armed() const {return replan_deadline_.has_value();}
    const std::string & stop_state() const {return stop_state_;}
    std::uint64_t goal_serial() const {return goal_serial_;}
    std::uint64_t followed_serial() const {return followed_serial_;}
    const Pose & planned_goal() const {return planned_goal_;}
    bool has_planned_goal() const {return has_planned_goal_;}
    double last_plan_cost() const {return last_plan_cost_;}

    // 旧请求结束后才把排队目标变成当前任务，并发布 planning。
    bool ensure_target();
    bool actions_idle() const;
    bool plan_in_flight() const {return plan_open_;}
    const std::string & plan_error() const {return plan_error_;}
    // 每个行为树周期调用：重规划时限、请求超时、取消完成。
    void poll_background();

    PlanState start_plan();
    PlanState poll_plan(Path & path);
    void halt_plan();

    // 规划器已明确报告无路。执行保持暂停，直到新路径成功或 replan_patience 到期。
    bool execution_paused() const {return replan_deadline_.has_value();}

    // 把路径交给控制器。正在执行时，新路径更新当前目标，不取消控制器。
    ExecState start_execution(const Path & path);
    ExecState poll_execution();
    void halt_execution();

    // 按 planner_frequency 检查正在执行的路径。blocked 的 error 为 route_blocked 或 route_outside。
    CheckState poll_route(const Path & path, std::string & error);
    bool execution_active() const {return active_path_.has_value();}

private:
    using PlanHandle = rclcpp_action::ClientGoalHandle<GetPath>;
    using ExecHandle = rclcpp_action::ClientGoalHandle<ExePath>;
    using Json = nlohmann::ordered_json;

    struct PlanRecord {
        std::uint64_t epoch{0};
        bool done{false};
        bool rejected{false};
        rclcpp_action::ResultCode code{rclcpp_action::ResultCode::UNKNOWN};
        GetPath::Result result;
        PlanHandle::SharedPtr handle;
    };

    void publish_status(
        const std::string & state, const Json & fields = Json::object(), bool quiet = false);
    void stop(const std::string & state, const Json & fields = Json::object());
    void new_goal(const Pose & pose);
    void begin_replan(std::uint8_t state, std::uint32_t segment);
    void pause_execution(std::uint32_t outcome);
    bool busy() const;
    void cancel_plan_handle(const PlanHandle::SharedPtr & handle);
    void cancel_exec_handle(const ExecHandle::SharedPtr & handle);
    void remember_plan(PlanState state, std::string error);
    static std::string plan_error(std::uint32_t outcome);

    rclcpp::Node::SharedPtr node_;
    std::string planner_name_;
    std::string controller_name_;
    std::string goal_topic_;
    double planner_frequency_{2.0};
    double pose_timeout_{2.0};
    double path_progress_window_{2.0};
    double action_timeout_{15.0};
    double replan_patience_{15.0};
    double replan_retry_period_{0.5};
    double goal_tolerance_{0.05};

    rclcpp_action::Client<GetPath>::SharedPtr planner_;
    rclcpp_action::Client<ExePath>::SharedPtr controller_;
    rclcpp::Client<CheckPath>::SharedPtr path_checker_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
    rclcpp::Subscription<Pose>::SharedPtr goal_subscription_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;

    std::optional<Pose> target_;
    std::optional<Pose> queued_target_;
    std::optional<Path> active_path_;
    std::optional<Pose> current_pose_;
    Pose planned_goal_;
    bool has_planned_goal_{false};
    double pose_deadline_{0.0};
    double last_plan_ros_{0.0};
    double last_plan_cost_{0.0};
    double request_started_{0.0};
    std::size_t path_progress_{0};
    int plan_count_{0};
    int pending_sends_{0};
    bool check_busy_{false};
    bool plan_open_{false};
    std::uint64_t epoch_{0};
    std::uint64_t sequence_{0};
    std::uint64_t goal_serial_{0};
    std::uint64_t followed_serial_{0};
    std::optional<double> stop_started_;
    std::optional<double> replan_deadline_;
    std::string stop_state_;
    std::unordered_map<std::uint64_t, ExecHandle::SharedPtr> executions_;

    std::optional<PlanRecord> plan_;
    std::optional<PlanState> plan_report_;
    std::string plan_error_;
    Path plan_path_;

    std::optional<ExecState> exec_report_;
    std::uint64_t exec_sequence_{0};
    bool exec_open_{false};

    enum class CheckReport { none, blocked, failed };
    CheckReport check_report_{CheckReport::none};
    std::string check_error_;
};

}  // namespace meshnav_bringup
