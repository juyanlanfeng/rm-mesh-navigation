#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace meshnav_bringup {

inline std::pair<nav_msgs::msg::Path, std::size_t> remaining_path(
    const nav_msgs::msg::Path & path, const geometry_msgs::msg::PoseStamped & current,
    std::size_t progress, double window) {
    if (path.poses.empty() || current.header.frame_id != path.header.frame_id) {
        throw std::invalid_argument("Cannot check route: empty path or mismatched feedback frame");
    }
    if (progress >= path.poses.size()) {
        throw std::invalid_argument("Cannot check route: invalid path progress");
    }
    auto xyz = [](const geometry_msgs::msg::PoseStamped & pose) {
            const auto & p = pose.pose.position;
            return std::array<double, 3>{p.x, p.y, p.z};
        };
    const auto position = xyz(current);
    double best_error = std::numeric_limits<double>::infinity();
    std::size_t best_index = progress;
    geometry_msgs::msg::PoseStamped join = path.poses[progress];
    double distance = 0.0;
    for (std::size_t i = progress; i + 1 < path.poses.size(); ++i) {
        const auto a = xyz(path.poses[i]);
        const auto b = xyz(path.poses[i + 1]);
        std::array<double, 3> delta{};
        double length2 = 0.0;
        double dot = 0.0;
        for (std::size_t j = 0; j < 3; ++j) {
            delta[j] = b[j] - a[j];
            length2 += delta[j] * delta[j];
            dot += (position[j] - a[j]) * delta[j];
        }
        const double t = length2 > 0.0 ? std::clamp(dot / length2, 0.0, 1.0) : 0.0;
        double error = 0.0;
        std::array<double, 3> point{};
        for (std::size_t j = 0; j < 3; ++j) {
            point[j] = a[j] + t * delta[j];
            error += (position[j] - point[j]) * (position[j] - point[j]);
        }
        if (error < best_error) {
            best_error = error;
            best_index = i;
            join = path.poses[i];
            join.pose.position.x = point[0];
            join.pose.position.y = point[1];
            join.pose.position.z = point[2];
        }
        distance += std::sqrt(length2);
        if (distance >= window) {
            break;
        }
    }
    nav_msgs::msg::Path result;
    result.header = path.header;
    result.poses = {current, join};
    result.poses.insert(
        result.poses.end(), path.poses.begin() + static_cast<std::ptrdiff_t>(best_index + 1),
        path.poses.end());
    return {std::move(result), best_index};
}

inline bool valid_goal(const geometry_msgs::msg::PoseStamped & pose) {
    const auto & p = pose.pose.position;
    const auto & q = pose.pose.orientation;
    const std::array<double, 7> values{p.x, p.y, p.z, q.x, q.y, q.z, q.w};
    if (pose.header.frame_id.empty() ||
        !std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);})) {
        return false;
    }
    return q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w >= 1e-6;
}

inline double position_distance(
    const geometry_msgs::msg::PoseStamped & a, const geometry_msgs::msg::PoseStamped & b) {
    if (a.header.frame_id != b.header.frame_id) {
        return std::numeric_limits<double>::infinity();
    }
    const double dx = a.pose.position.x - b.pose.position.x;
    const double dy = a.pose.position.y - b.pose.position.y;
    const double dz = a.pose.position.z - b.pose.position.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace meshnav_bringup
