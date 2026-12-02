#include "meshnav_bringup/stop_and_drain.hpp"

#include "meshnav_bringup/bt_common.hpp"

namespace meshnav_behavior_trees {

StopAndDrain::StopAndDrain(const std::string & name, const BT::NodeConfiguration & config)
: BT::StatefulActionNode(name, config) {
}

BT::PortsList StopAndDrain::providedPorts() {
    return {BT::InputPort<std::string>("error")};
}

BT::NodeStatus StopAndDrain::onStart() {
    return onRunning();
}

BT::NodeStatus StopAndDrain::onRunning() {
    // 取消结果不能覆盖 {nav_error}，这里只等待 MBF 把旧请求释放掉。
    if (gateway_from(*this)->actions_idle()) {
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
}

void StopAndDrain::onHalted() {
}

}  // namespace meshnav_behavior_trees
