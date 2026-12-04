#pragma once

#include "behaviortree_cpp_v3/control_node.h"

namespace meshnav_behavior_trees {

// 每个行为树周期都重新规划。子节点顺序固定：ComputeMeshPath、TruncatePath、FollowMeshPath。
class ReplanEveryTick : public BT::ControlNode {
public:
    ReplanEveryTick(const std::string & name, const BT::NodeConfiguration & config);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;
    void halt() override;

private:
    bool have_path_{false};
};

}  // namespace meshnav_behavior_trees
