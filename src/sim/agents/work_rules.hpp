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

inline double minimum_fuel(const FlightRead& ship) noexcept {
    return std::min(reserve_fuel, ship.maximum_fuel_mass * .5);
}

inline constexpr double harbor_speed = 90.;

// Оценка по той же тяге и расходу, что использует физика. Текущая масса даёт
// запас по сравнению с уменьшающейся при разгоне массой.
inline double maneuver_fuel(const SpacecraftRead& ship, double delta_v) noexcept {
    double thrust = 0;
    double flow = 0;
    for (auto engine : ship.engines) {
        thrust += engine.maximum_thrust;
        flow += engine.mass_flow_at_full_thrust();
    }
    return thrust > 0 ? ship.body.mass * delta_v * flow / thrust : 0.;
}

inline double service_reserve(const SpacecraftRead& ship) noexcept {
    // Вне дока закладываем разгон, торможение и манёвр у причала.
    return std::min(ship.maximum_fuel_mass * .5,
        minimum_fuel(ship) + maneuver_fuel(ship, 3 * harbor_speed));
}

struct NeedAssessment {
    CrewNeed kind{};
    bool mandatory{};
};

// Оцениваем остаток независимо от профессии. При равной срочности спасаем корпус.
inline NeedAssessment assess_needs(const SpacecraftRead& ship, bool service_pending = false) noexcept {
    const bool tank = ship.maximum_fuel_mass > 0;
    if (ship.hit_points < ship.maximum_hit_points * .2) return {CrewNeed::Repair, true};
    // Сам захват причалом не удовлетворяет потребность. Сохраняем порог
    // захода, пока заявка не исполнена или не снята.
    const auto reserve = ship.docked() && !service_pending ? minimum_fuel(ship) : service_reserve(ship);
    if (tank && ship.fuel_mass < reserve)
        return {CrewNeed::Fuel, true};
    if (ship.hit_points < ship.maximum_hit_points * .5) return {CrewNeed::Repair, false};
    if (tank && ship.fuel_mass < std::min(2 * reserve, ship.maximum_fuel_mass * .75))
        return {CrewNeed::Fuel, false};
    // Отсутствие заряда исключает переходы, но не запрещает местную работу.
    if (ship.energy && ship.warp_energy_j <= 0) return {CrewNeed::WarpEnergy, false};
    return {};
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
