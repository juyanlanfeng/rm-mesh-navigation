#include "meshnav_bringup/truncate_path.hpp"

#include <cmath>

#include "nav_msgs/msg/path.hpp"

namespace meshnav_behavior_trees {
namespace {
double segment_length(
    const geometry_msgs::msg::PoseStamped & a, const geometry_msgs::msg::PoseStamped & b) {
    const double dx = a.pose.position.x - b.pose.position.x;
    const double dy = a.pose.position.y - b.pose.position.y;
    const double dz = a.pose.position.z - b.pose.position.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}
}  // namespace

TruncatePath::TruncatePath(const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config) {
}

BT::PortsList TruncatePath::providedPorts() {
    return {
        BT::InputPort<double>("distance"),
        BT::InputPort<nav_msgs::msg::Path>("input_path"),
        BT::OutputPort<nav_msgs::msg::Path>("output_path")
    };
}

BT::NodeStatus TruncatePath::tick() {
    nav_msgs::msg::Path input;
    double distance = 0.0;
    if (!getInput("input_path", input) || !getInput("distance", distance)) {
        return BT::NodeStatus::FAILURE;
    }
    if (distance <= 0.0 || input.poses.size() < 2) {
        setOutput("output_path", input);
        return BT::NodeStatus::SUCCESS;
    }
    double removed = 0.0;
    for (std::size_t index = input.poses.size() - 1; index > 0; --index) {
        const double length = segment_length(input.poses[index], input.poses[index - 1]);
        if (length <= 0.0) {
            continue;
        }
        if (removed + length >= distance) {
            const double alpha = (distance - removed) / length;
            nav_msgs::msg::Path output = input;
            auto endpoint = input.poses[index];
            endpoint.pose.position.x += alpha * (input.poses[index - 1].pose.position.x - endpoint.pose.position.x);
            endpoint.pose.position.y += alpha * (input.poses[index - 1].pose.position.y - endpoint.pose.position.y);
            endpoint.pose.position.z += alpha * (input.poses[index - 1].pose.position.z - endpoint.pose.position.z);
            output.poses.resize(index);
            output.poses.push_back(endpoint);
            setOutput("output_path", output);
            return BT::NodeStatus::SUCCESS;
        }
        removed += length;
    }
    nav_msgs::msg::Path output = input;
    output.poses.resize(1);
    setOutput("output_path", output);
    return BT::NodeStatus::SUCCESS;
}

}  // namespace meshnav_behavior_trees
