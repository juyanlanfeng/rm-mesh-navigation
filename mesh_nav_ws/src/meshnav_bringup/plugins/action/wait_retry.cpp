#include "meshnav_bringup/wait_retry.hpp"

#include <chrono>

#include "meshnav_bringup/bt_common.hpp"
#include "meshnav_bringup/error_policy.hpp"

namespace meshnav_behavior_trees {
namespace {
double monotonic() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

WaitRetry::WaitRetry(const std::string & name, const BT::NodeConfiguration & config)
: BT::StatefulActionNode(name, config) {
}

BT::PortsList WaitRetry::providedPorts() {
    return {
        BT::InputPort<double>("seconds"),
        BT::InputPort<std::string>("error")
    };
}

BT::NodeStatus WaitRetry::onStart() {
    std::string error;
    getInput("error", error);
    const auto gateway = gateway_from(*this);
    if (classify_recovery(error, gateway->replan_armed()) == RecoveryKind::fatal ||
        gateway->stop_state() == "cancel_requested" || gateway->stop_state() == "failed") {
        return BT::NodeStatus::FAILURE;
    }
    seconds_ = 0.0;
    getInput("seconds", seconds_);
    if (seconds_ <= 0.0) {
        return BT::NodeStatus::SUCCESS;
    }
    started_ = monotonic();
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitRetry::onRunning() {
    const auto gateway = gateway_from(*this);
    if (gateway->stop_state() == "cancel_requested" || gateway->stop_state() == "failed") {
        return BT::NodeStatus::FAILURE;
    }
    if (monotonic() - started_ >= seconds_) {
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
}

void WaitRetry::onHalted() {
}

}  // namespace meshnav_behavior_trees
