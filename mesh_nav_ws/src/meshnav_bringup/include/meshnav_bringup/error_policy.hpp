#pragma once

#include <string>

namespace meshnav_behavior_trees {

inline bool is_route_blocked(const std::string & error) {
    return error == "route_blocked" || error == "route_outside";
}

inline bool is_temporary_plan_failure(const std::string & error) {
    return error == "no_path" || error == "blocked_start" || error == "blocked_goal";
}

// 受阻和目标更换立刻重试；只有已经进入重规划窗口的暂时无路才按间隔重试。
enum class RecoveryKind { immediate, delayed, fatal };

inline RecoveryKind classify_recovery(const std::string & error, bool replan_armed) {
    if (is_route_blocked(error) || error == "goal_changed") {
        return RecoveryKind::immediate;
    }
    if (is_temporary_plan_failure(error) && replan_armed) {
        return RecoveryKind::delayed;
    }
    return RecoveryKind::fatal;
}

}  // namespace meshnav_behavior_trees
