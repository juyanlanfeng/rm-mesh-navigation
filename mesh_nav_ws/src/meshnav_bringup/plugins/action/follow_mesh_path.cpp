#include "meshnav_bringup/follow_mesh_path.hpp"

#include "meshnav_bringup/bt_common.hpp"

namespace meshnav_behavior_trees {

FollowMeshPath::FollowMeshPath(const std::string & name, const BT::NodeConfiguration & config)
: BT::StatefulActionNode(name, config) {
}

BT::PortsList FollowMeshPath::providedPorts() {
    return {
        BT::InputPort<nav_msgs::msg::Path>("path"),
        BT::OutputPort<std::string>("error")
    };
}

BT::NodeStatus FollowMeshPath::onStart() {
    return onRunning();
}

BT::NodeStatus FollowMeshPath::onRunning() {
    auto gateway = gateway_from(*this);
    auto state = gateway->poll_execution();
    if (state == meshnav_bringup::MbfGateway::ExecState::running && !gateway->execution_active()) {
        nav_msgs::msg::Path path;
        if (!getInput("path", path) || path.poses.empty()) {
            return failure_with(*this, "planner_failed");
        }
        state = gateway->start_execution(path);
        if (state != meshnav_bringup::MbfGateway::ExecState::running) {
            const auto consumed = gateway->poll_execution();
            if (consumed != meshnav_bringup::MbfGateway::ExecState::running) {
                state = consumed;
            }
        }
    }
    if (state == meshnav_bringup::MbfGateway::ExecState::succeeded) {
        return BT::NodeStatus::SUCCESS;
    }
    if (state == meshnav_bringup::MbfGateway::ExecState::failed) {
        const std::string reason = gateway->execution_error();
        return failure_with(*this, reason.empty() ? "planner_failed" : reason);
    }
    if (state == meshnav_bringup::MbfGateway::ExecState::dropped) {
        const auto & stop = gateway->stop_state();
        return failure_with(
            *this, stop == "cancel_requested" ? "cancel_requested" : "goal_changed");
    }
    return BT::NodeStatus::RUNNING;
}

void FollowMeshPath::onHalted() {
    gateway_from(*this)->halt_execution();
}

}  // namespace meshnav_behavior_trees
