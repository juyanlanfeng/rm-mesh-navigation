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
    // 第一次规划成功前序列号本来就不同。新目标会清掉已规划目标，由重规划节点丢掉旧路。
    if (gateway->goal_serial() == gateway->followed_serial() || !gateway->has_planned_goal()) {
        return BT::NodeStatus::RUNNING;
    }
    return failure_with(*this, "goal_changed");
}

}  // namespace meshnav_behavior_trees
