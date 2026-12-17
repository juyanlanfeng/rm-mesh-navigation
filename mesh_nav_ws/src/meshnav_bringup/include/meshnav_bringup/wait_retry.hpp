#pragma once

#include "behaviortree_cpp_v3/action_node.h"

namespace meshnav_behavior_trees {

class WaitRetry : public BT::StatefulActionNode {
public:
    WaitRetry(const std::string & name, const BT::NodeConfiguration & config);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    double seconds_{0.0};
    double started_{0.0};
};

}  // namespace meshnav_behavior_trees
