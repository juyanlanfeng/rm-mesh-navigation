#include <chrono>
#include <exception>
#include <memory>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "meshnav_bringup/compute_mesh_path.hpp"
#include "meshnav_bringup/follow_mesh_path.hpp"
#include "meshnav_bringup/goal_unchanged.hpp"
#include "meshnav_bringup/mbf_gateway.hpp"
#include "meshnav_bringup/monitor_remaining_path.hpp"
#include "meshnav_bringup/replan_every_tick.hpp"
#include "meshnav_bringup/retry_recoverable.hpp"
#include "meshnav_bringup/stop_and_drain.hpp"
#include "meshnav_bringup/truncate_path.hpp"
#include "meshnav_bringup/validate_goal.hpp"
#include "meshnav_bringup/wait_retry.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        auto node = std::make_shared<rclcpp::Node>("meshnav_navigator");
        auto gateway = std::make_shared<meshnav_bringup::MbfGateway>(node);

        BT::BehaviorTreeFactory factory;
        factory.registerNodeType<meshnav_behavior_trees::ValidateGoal>("ValidateGoal");
        factory.registerNodeType<meshnav_behavior_trees::ComputeMeshPath>("ComputeMeshPath");
        factory.registerNodeType<meshnav_behavior_trees::TruncatePath>("TruncatePath");
        factory.registerNodeType<meshnav_behavior_trees::GoalUnchanged>("GoalUnchanged");
        factory.registerNodeType<meshnav_behavior_trees::MonitorRemainingPath>("MonitorRemainingPath");
        factory.registerNodeType<meshnav_behavior_trees::FollowMeshPath>("FollowMeshPath");
        factory.registerNodeType<meshnav_behavior_trees::StopAndDrain>("StopAndDrain");
        factory.registerNodeType<meshnav_behavior_trees::WaitRetry>("WaitRetry");
        factory.registerNodeType<meshnav_behavior_trees::ReplanEveryTick>("ReplanEveryTick");
        factory.registerNodeType<meshnav_behavior_trees::RetryRecoverable>("RetryRecoverable");

        auto blackboard = BT::Blackboard::create();
        blackboard->set("gateway", gateway);
        blackboard->set("node", node);
        blackboard->set("planner_id", gateway->planner_name());
        blackboard->set("controller_id", gateway->controller_name());
        blackboard->set("stop_distance", 0.0);
        blackboard->set("goal_tolerance", gateway->goal_tolerance());
        blackboard->set("check_hz", gateway->planner_frequency());
        blackboard->set("patience_s", gateway->replan_patience());
        blackboard->set("retry_period_s", gateway->replan_retry_period());
        blackboard->set("nav_error", std::string{});
        blackboard->set("retry_delay", 0.0);

        const auto share = ament_index_cpp::get_package_share_directory("meshnav_bringup");
        auto tree = factory.createTreeFromFile(share + "/config/single_goal_tree.xml", blackboard);

        // 回调和 tick 共用单线程执行器。tick 放在定时器里，action 结果才能在下一次 tick 前入队。
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        bool running = false;
        auto timer = node->create_wall_timer(std::chrono::milliseconds(20), [&]() {
            gateway->poll_background();
            if (const auto goal = gateway->tree_goal()) {
                blackboard->set("goal", *goal);
            }
            if (!running && gateway->has_queued_goal()) {
                blackboard->set("nav_error", std::string{});
                tree.haltTree();
                running = true;
            }
            if (running) {
                const auto status = tree.tickRoot();
                if (status != BT::NodeStatus::RUNNING) {
                    running = false;
                    tree.haltTree();
                }
            }
        });
        executor.spin();
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger("meshnav_navigator"), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
