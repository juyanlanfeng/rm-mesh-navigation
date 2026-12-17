#include "meshnav_bringup/retry_recoverable.hpp"

#include <stdexcept>

#include "meshnav_bringup/bt_common.hpp"
#include "meshnav_bringup/error_policy.hpp"

namespace meshnav_behavior_trees {

RetryRecoverable::RetryRecoverable(
    const std::string & name, const BT::NodeConfiguration & config)
: BT::ControlNode(name, config) {
}

BT::PortsList RetryRecoverable::providedPorts() {
    return {
        BT::InputPort<std::string>("error"),
        BT::InputPort<double>("patience_s"),
        BT::InputPort<double>("retry_period_s"),
        BT::OutputPort<double>("retry_delay")
    };
}

BT::NodeStatus RetryRecoverable::tick() {
    if (childrenCount() != 2) {
        throw std::logic_error("RetryRecoverable requires exactly two children");
    }
    if (child_index_ == 0) {
        const auto status = children_nodes_[0]->executeTick();
        if (status == BT::NodeStatus::RUNNING) {
            return status;
        }
        if (status == BT::NodeStatus::SUCCESS) {
            fatal_ = false;
            return status;
        }
        std::string error;
        getInput("error", error);
        const auto kind = classify_recovery(error, gateway_from(*this)->replan_armed());
        fatal_ = kind == RecoveryKind::fatal;
        double delay = 0.0;
        if (kind == RecoveryKind::delayed) {
            getInput("retry_period_s", delay);
        }
        setOutput("retry_delay", delay);
        haltChild(0);
        child_index_ = 1;
    }
    const auto status = children_nodes_[1]->executeTick();
    if (status == BT::NodeStatus::RUNNING) {
        return status;
    }
    haltChild(1);
    child_index_ = 0;
    if (status == BT::NodeStatus::FAILURE || fatal_) {
        fatal_ = false;
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
}

void RetryRecoverable::halt() {
    child_index_ = 0;
    fatal_ = false;
    BT::ControlNode::halt();
}

}  // namespace meshnav_behavior_trees
