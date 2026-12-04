#include "meshnav_bringup/replan_every_tick.hpp"

#include <stdexcept>

#include "meshnav_bringup/bt_common.hpp"

namespace meshnav_behavior_trees {

ReplanEveryTick::ReplanEveryTick(const std::string & name, const BT::NodeConfiguration & config)
: BT::ControlNode(name, config) {
}

BT::PortsList ReplanEveryTick::providedPorts() {
    return {};
}

BT::NodeStatus ReplanEveryTick::tick() {
    if (childrenCount() != 3) {
        throw std::logic_error(
            "ReplanEveryTick requires ComputeMeshPath, TruncatePath, and FollowMeshPath");
    }
    auto * compute = children_nodes_[0];
    auto * truncate = children_nodes_[1];
    auto * follow = children_nodes_[2];
    const auto gateway = gateway_from(*this);
    if (gateway->goal_serial() != gateway->followed_serial()) {
        have_path_ = false;
    }

    // 上一次规划已经结束才重新开始。进行中的规划继续等，避免每个周期都取消。
    if (compute->status() == BT::NodeStatus::SUCCESS ||
        compute->status() == BT::NodeStatus::FAILURE) {
        haltChild(0);
    }
    const auto planned = compute->executeTick();
    if (planned == BT::NodeStatus::FAILURE) {
        haltChildren();
        have_path_ = false;
        return BT::NodeStatus::FAILURE;
    }
    if (planned == BT::NodeStatus::SUCCESS) {
        if (truncate->executeTick() != BT::NodeStatus::SUCCESS) {
            haltChildren();
            have_path_ = false;
            return BT::NodeStatus::FAILURE;
        }
        have_path_ = gateway->goal_serial() == gateway->followed_serial();
    }
    // 规划还在计算时继续跟当前路径。规划器已经报告无路时，暂停执行并继续规划。
    if (gateway->execution_paused()) {
        have_path_ = false;
        if (follow->status() == BT::NodeStatus::RUNNING) {
            haltChild(2);
        }
    }
    if (!have_path_) {
        return BT::NodeStatus::RUNNING;
    }
    const auto followed = follow->executeTick();
    if (followed != BT::NodeStatus::RUNNING) {
        haltChildren();
        have_path_ = false;
    }
    return followed;
}

void ReplanEveryTick::halt() {
    have_path_ = false;
    BT::ControlNode::halt();
}

}  // namespace meshnav_behavior_trees
