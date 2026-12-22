#pragma once

#include "behaviortree_cpp_v3/action_node.h"

namespace meshnav_behavior_trees {

class TruncatePath : public BT::SyncActionNode {
public:
    TruncatePath(const std::string & name, const BT::NodeConfiguration & config);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;
};

}  // namespace meshnav_behavior_trees
