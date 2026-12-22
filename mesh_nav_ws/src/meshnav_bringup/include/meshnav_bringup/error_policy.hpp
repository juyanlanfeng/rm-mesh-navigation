#pragma once

#include <string>

namespace meshnav_behavior_trees {

inline bool is_route_blocked(const std::string & error) {
    return error == "route_blocked" || error == "route_outside";
}

inline bool is_temporary_plan_failure(const std::string & error) {
    return error == "no_path" || error == "blocked_start" || error == "blocked_goal";
}

// 原来会停车的故障现在都重规划。窗口内的规划失败按间隔重试。
enum class RecoveryKind { immediate, delayed, fatal };

inline bool needs_replan(const std::string & error) {
    return error == "stuck" || error == "pose_timeout" || error == "check_failed" ||
        error == "route_unknown" || error == "planner_failed" || error == "periodic_replan" ||
        error == "recovery_required";
}

inline RecoveryKind classify_recovery(const std::string & error, bool replan_armed) {
    if (is_route_blocked(error) || error == "goal_changed" || needs_replan(error)) {
        return RecoveryKind::immediate;
    }
    if (is_temporary_plan_failure(error) && replan_armed) {
        return RecoveryKind::delayed;
    }
    return RecoveryKind::fatal;
}

}  // namespace meshnav_behavior_trees
