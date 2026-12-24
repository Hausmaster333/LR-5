#pragma once

#include <sim/agents/agent_simulation.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace sim::civilian_rules {

inline agents::ActionKind service_action(agents::ServiceKind kind) {
    return kind == agents::ServiceKind::Refuel ? agents::ActionKind::Refuel : agents::ActionKind::Repair;
}

inline constexpr std::uint64_t loaded = 1U;
inline constexpr std::uint64_t delivered = 2U;
inline constexpr std::uint64_t surveyed = 4U;
inline constexpr std::uint64_t serviced = 8U;
inline constexpr std::uint64_t docked = 16U;
inline constexpr std::uint64_t on_site = 32U;
inline constexpr std::uint32_t normal_goal = 1U;
inline constexpr std::uint32_t service_goal = 2U;
inline constexpr std::uint32_t scout_goal_base = 100U;
inline constexpr std::uint64_t status_period = 120U;
inline constexpr std::uint64_t status_lifetime = 3U * status_period;
inline constexpr double reserve_fuel = 30.0;

inline bool needs_maintenance(double fuel, double integrity, double maximum) noexcept {
    return fuel < 2.0 * reserve_fuel || integrity < maximum * 0.5;
}


inline std::uint64_t whole(double value) {
    constexpr auto safe_maximum = static_cast<double>(std::numeric_limits<std::uint64_t>::max()) / 2.0;
    return static_cast<std::uint64_t>(std::clamp(std::isfinite(value) ? value : 0.0, 0.0, safe_maximum));
}

inline spatial::Point location(const Vec2& point) {
    return {point.x, point.y};
}

struct WorkEffect {
    agents::ActionKind action;
    std::uint32_t point;
    std::uint64_t effect;
};

inline std::optional<WorkEffect> work_effect(const CivilianTask& task, std::uint32_t goal, bool has_cargo) {
    if (goal == normal_goal && task.reposition)
        return WorkEffect{agents::ActionKind::Arrive, task.objectives.front(), delivered};
    if (goal == normal_goal && task.role == agents::Role::Cargo)
        return has_cargo ? WorkEffect{agents::ActionKind::Deliver, task.objectives.front(), delivered}
                         : WorkEffect{agents::ActionKind::Load, task.pickup, loaded};
    if (task.role == agents::Role::Scout && goal >= scout_goal_base) {
        const auto index = goal - scout_goal_base;
        if (index < task.objectives.size())
            return WorkEffect{agents::ActionKind::Survey, task.objectives[index], surveyed};
    }
    return {};
}

inline bool in_warp_space(const FlightRead& ship) {
    return ship.warp_drive.execution.state == WarpState::Transit;
}


}
