#include "meshnav_bringup/compute_mesh_path.hpp"

#include "meshnav_bringup/bt_common.hpp"

namespace meshnav_behavior_trees {

ComputeMeshPath::ComputeMeshPath(const std::string & name, const BT::NodeConfiguration & config)
: BT::StatefulActionNode(name, config) {
}

BT::PortsList ComputeMeshPath::providedPorts() {
    return {
        BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
        BT::InputPort<std::string>("planner_id"),
        BT::OutputPort<nav_msgs::msg::Path>("path"),
        BT::OutputPort<std::string>("error")
    };
}

BT::NodeStatus ComputeMeshPath::onStart() {
    return onRunning();
}

BT::NodeStatus ComputeMeshPath::onRunning() {
    auto gateway = gateway_from(*this);
    nav_msgs::msg::Path path;
    auto state = gateway->poll_plan(path);
    if (state == meshnav_bringup::MbfGateway::PlanState::running && !gateway->plan_in_flight()) {
        if (!gateway->task_active() && !gateway->ensure_target()) {
            const auto & stop = gateway->stop_state();
            if (stop == "cancel_requested") {
                return failure_with(*this, "cancel_requested");
            }
            if (stop == "failed") {
                return failure_with(*this, "already_failed");
            }
            return BT::NodeStatus::RUNNING;
        }
        state = gateway->start_plan();
        if (state == meshnav_bringup::MbfGateway::PlanState::running) {
            state = gateway->poll_plan(path);
        }
    }
    if (state == meshnav_bringup::MbfGateway::PlanState::running) {
        return BT::NodeStatus::RUNNING;
    }
    if (state == meshnav_bringup::MbfGateway::PlanState::succeeded) {
        setOutput("path", path);
        return BT::NodeStatus::SUCCESS;
    }
    // 规划器已报告无路，执行已暂停。保持 RUNNING，下个周期继续规划。
    if (state == meshnav_bringup::MbfGateway::PlanState::waiting) {
        return BT::NodeStatus::RUNNING;
    }
    if (state == meshnav_bringup::MbfGateway::PlanState::failed) {
        gateway->poll_plan(path);
    }
    return failure_with(*this, gateway->plan_error());
}

void ComputeMeshPath::onHalted() {
    gateway_from(*this)->halt_plan();
}

}  // namespace meshnav_behavior_trees
