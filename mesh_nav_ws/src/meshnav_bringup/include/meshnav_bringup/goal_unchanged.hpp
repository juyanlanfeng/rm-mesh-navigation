#pragma once

#include "behaviortree_cpp_v3/condition_node.h"

namespace meshnav_behavior_trees {

class GoalUnchanged : public BT::ConditionNode {
public:
    GoalUnchanged(const std::string & name, const BT::NodeConfiguration & config);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;
};

}  // namespace meshnav_behavior_trees
