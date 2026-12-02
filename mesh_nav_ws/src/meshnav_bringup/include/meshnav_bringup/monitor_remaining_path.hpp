#pragma once

#include "behaviortree_cpp_v3/action_node.h"

namespace meshnav_behavior_trees {

class MonitorRemainingPath : public BT::StatefulActionNode {
public:
    MonitorRemainingPath(const std::string & name, const BT::NodeConfiguration & config);

    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;
};

}  // namespace meshnav_behavior_trees
