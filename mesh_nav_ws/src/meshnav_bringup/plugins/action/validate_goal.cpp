#include "meshnav_bringup/validate_goal.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "meshnav_bringup/bt_common.hpp"
#include "meshnav_bringup/route_geometry.hpp"

namespace meshnav_behavior_trees
{

ValidateGoal::ValidateGoal(const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList ValidateGoal::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
    BT::OutputPort<std::string>("error")
  };
}

BT::NodeStatus ValidateGoal::tick()
{
  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("goal", goal) || !meshnav_bringup::valid_goal(goal)) {
    return failure_with(*this, "invalid_goal");
  }
  return BT::NodeStatus::SUCCESS;
}

}  // namespace meshnav_behavior_trees
