#include "meshnav_bringup/goal_unchanged.hpp"

#include "meshnav_bringup/bt_common.hpp"

namespace meshnav_behavior_trees {

GoalUnchanged::GoalUnchanged(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config) {
}

BT::PortsList GoalUnchanged::providedPorts() {
    return {
        BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
        BT::InputPort<double>("goal_tolerance"),
        BT::OutputPort<std::string>("error")
    };
}

BT::NodeStatus GoalUnchanged::tick() {
    const auto gateway = gateway_from(*this);
    // 新目标已经在回调里取消了当前执行；这里只负责让并行节点转入停车和重规划。
    if (gateway->goal_serial() != gateway->followed_serial()) {
        return failure_with(*this, "goal_changed");
    }
    return BT::NodeStatus::RUNNING;
}

}  // namespace meshnav_behavior_trees
