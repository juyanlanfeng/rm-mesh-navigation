#include "meshnav_bringup/monitor_remaining_path.hpp"

#include "meshnav_bringup/bt_common.hpp"

namespace meshnav_behavior_trees {

MonitorRemainingPath::MonitorRemainingPath(
    const std::string & name, const BT::NodeConfiguration & config)
: BT::StatefulActionNode(name, config) {
}

BT::PortsList MonitorRemainingPath::providedPorts() {
    return {
        BT::InputPort<nav_msgs::msg::Path>("path"),
        BT::InputPort<double>("check_hz"),
        BT::OutputPort<std::string>("error")
    };
}

BT::NodeStatus MonitorRemainingPath::onStart() {
    return onRunning();
}

BT::NodeStatus MonitorRemainingPath::onRunning() {
    nav_msgs::msg::Path path;
    getInput("path", path);
    std::string error;
    const auto state = gateway_from(*this)->poll_route(path, error);
    if (state == meshnav_bringup::MbfGateway::CheckState::running) {
        return BT::NodeStatus::RUNNING;
    }
    return failure_with(*this, error);
}

void MonitorRemainingPath::onHalted() {
}

}  // namespace meshnav_behavior_trees
