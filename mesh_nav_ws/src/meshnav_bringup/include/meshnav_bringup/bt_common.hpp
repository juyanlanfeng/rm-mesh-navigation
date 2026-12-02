#pragma once

#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "meshnav_bringup/mbf_gateway.hpp"

namespace meshnav_behavior_trees {

inline std::shared_ptr<meshnav_bringup::MbfGateway> gateway_from(const BT::TreeNode & node) {
    return node.config().blackboard->get<std::shared_ptr<meshnav_bringup::MbfGateway>>("gateway");
}

inline BT::NodeStatus failure_with(BT::TreeNode & node, const std::string & error) {
    node.setOutput("error", error);
    return BT::NodeStatus::FAILURE;
}

}  // namespace meshnav_behavior_trees
