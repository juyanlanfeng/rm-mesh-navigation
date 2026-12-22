#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mbf_msgs/action/get_path.hpp"
#include "mbf_msgs/srv/check_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "scan_planner_msgs/msg/recovery_status.hpp"
#include "scan_planner_msgs/msg/reference_path.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace meshnav_bringup {

// MBF 的 action / service 句柄和迟到回调。行为树节点只发起请求并查看结果。
class MbfGateway {
public:
    using Pose = geometry_msgs::msg::PoseStamped;
    using Path = nav_msgs::msg::Path;
    using ReferencePath = scan_planner_msgs::msg::ReferencePath;
    using RecoveryStatus = scan_planner_msgs::msg::RecoveryStatus;
    using GetPath = mbf_msgs::action::GetPath;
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

    ExecState start_execution(const Path & path);
    ExecState poll_execution();
    void halt_execution();
    const std::string & execution_error() const {return exec_error_;}

    // 按 planner_frequency 检查正在执行的路径。blocked 的 error 为 route_blocked 或 route_outside。
    CheckState poll_route(const Path & path, std::string & error);
    bool execution_active() const {return active_path_.has_value();}

private:
    using PlanHandle = rclcpp_action::ClientGoalHandle<GetPath>;
    using Json = nlohmann::ordered_json;

    struct PlanRecord {
        std::uint64_t epoch{0};
        bool done{false};
        bool rejected{false};
        rclcpp_action::ResultCode code{rclcpp_action::ResultCode::UNKNOWN};
        GetPath::Result result;
        PlanHandle::SharedPtr handle;
    };

    void publish_status(const std::string & state, const Json & fields = Json::object());
    void stop(const std::string & state, const Json & fields = Json::object());
    void new_goal(const Pose & pose);
    void on_recovery_status(const RecoveryStatus::SharedPtr msg);
    void persist_mission_id();
    void begin_replan(std::uint8_t state, std::uint32_t segment);
    void request_replan(const std::string & error, const std::string & message);
    bool busy() const;
    bool update_robot_pose();
    bool goal_reached() const;
    bool is_stuck() const;
    void cancel_plan_handle(const PlanHandle::SharedPtr & handle);
    void remember_plan(PlanState state, std::string error);
    static std::string plan_error(std::uint32_t outcome);

    rclcpp::Node::SharedPtr node_;
    std::string planner_name_;
    std::string goal_topic_;
    std::string path_topic_;
    std::string recovery_topic_;
    std::string global_frame_{"map"};
    std::string robot_frame_{"base_footprint"};
    double planner_frequency_{2.0};
    double xy_goal_tolerance_{0.5};
    double stuck_timeout_{10.0};
    double stuck_distance_{0.15};
    double replan_period_{0.0};
    double pose_timeout_{2.0};
    double path_progress_window_{2.0};
    double action_timeout_{15.0};
    double replan_patience_{15.0};
    double replan_retry_period_{0.5};
    double goal_tolerance_{0.05};

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp_action::Client<GetPath>::SharedPtr planner_;
    rclcpp::Client<CheckPath>::SharedPtr path_checker_;
    rclcpp::Publisher<ReferencePath>::SharedPtr path_publisher_;
    rclcpp::Publisher<Path>::SharedPtr path_view_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
    rclcpp::Subscription<Pose>::SharedPtr goal_subscription_;
    rclcpp::Subscription<RecoveryStatus>::SharedPtr recovery_subscription_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;

    std::optional<Pose> target_;
    std::optional<Pose> queued_target_;
    std::optional<Path> active_path_;
    std::optional<Pose> current_pose_;
    std::optional<Pose> progress_pose_;
    double progress_stamp_{0.0};
    Pose planned_goal_;
    bool has_planned_goal_{false};
    double pose_deadline_{0.0};
    double last_plan_ros_{0.0};
    double last_publish_stamp_{0.0};
    double last_plan_cost_{0.0};
    double request_started_{0.0};
    std::size_t path_progress_{0};
    int plan_count_{0};
    bool check_busy_{false};
    bool plan_open_{false};
    std::uint64_t epoch_{0};
    std::uint64_t sequence_{0};
    std::uint64_t goal_serial_{0};
    std::uint64_t followed_serial_{0};
    std::optional<double> stop_started_;
    std::optional<double> replan_deadline_;
    std::string stop_state_;
    bool recovery_pending_{false};
    std::uint64_t recovery_id_{0};
    std::uint64_t mission_id_{0};
    std::string mission_serial_file_;

    std::optional<PlanRecord> plan_;
    std::optional<PlanState> plan_report_;
    std::string plan_error_;
    Path plan_path_;

    std::optional<ExecState> exec_report_;
    std::string exec_error_;
    std::uint64_t exec_sequence_{0};
    bool exec_open_{false};

    enum class CheckReport { none, blocked, failed };
    CheckReport check_report_{CheckReport::none};
    std::string check_error_;
};

}  // namespace meshnav_bringup
