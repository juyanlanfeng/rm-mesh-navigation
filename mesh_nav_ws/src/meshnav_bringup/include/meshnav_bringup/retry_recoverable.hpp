#pragma once

#include "behaviortree_cpp_v3/control_node.h"

namespace meshnav_behavior_trees {

class RetryRecoverable : public BT::ControlNode {
public:
    RetryRecoverable(const std::string & name, const BT::NodeConfiguration & config);

    static BT::PortsList providedPorts();

    BT::NodeStatus tick() override;
    void halt() override;

private:
    std::size_t child_index_{0};
    bool fatal_{false};
};

}  // namespace meshnav_behavior_trees
