#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace agents {

struct ApproachVector { double x{}, y{}; };
struct ApproachLimits {
    double radius{}, range{}, speed{}, acceleration{}, arrival_speed{}, reserve{};
    std::uint64_t total_ticks{}, stalled_ticks{};
};
struct ApproachSample {
    ApproachVector offset; // Маяк относительно корабля.
    ApproachVector relative_velocity; // Скорость корабля относительно маяка.
    double fuel{};
    std::uint64_t elapsed{}, stalled{};
    bool authorized{}, same_scene{};
};
enum class ApproachStatus {
    Steering,
    Arrived,
    Rejected
};
struct ApproachDecision {
    ApproachStatus status{ApproachStatus::Rejected};
    ApproachVector acceleration;
};

inline ApproachDecision civilian_approach(const ApproachSample& sample, const ApproachLimits& limits) {
    const auto positive = [](double n) { return std::isfinite(n) && n > 0; };
    const auto nonnegative = [](double n) { return std::isfinite(n) && n >= 0; };
    if (!sample.authorized || !sample.same_scene || !positive(limits.radius)
        || !positive(limits.range) || limits.range < limits.radius || !positive(limits.speed)
        || !positive(limits.acceleration) || !nonnegative(limits.arrival_speed)
        || !nonnegative(limits.reserve) || !nonnegative(sample.fuel)) return {};
    const auto distance = std::hypot(sample.offset.x, sample.offset.y);
    const auto relative_speed = std::hypot(sample.relative_velocity.x, sample.relative_velocity.y);
    if (!std::isfinite(distance) || !std::isfinite(relative_speed) || distance > limits.range) return {};
    if (distance <= limits.radius && relative_speed <= limits.arrival_speed)
        return {ApproachStatus::Arrived, {}};
    if (sample.fuel <= limits.reserve || sample.elapsed >= limits.total_ticks
        || sample.stalled >= limits.stalled_ticks) return {};
    // Замедляемся у маяка; внутри радиуса гасим относительную скорость.
    const auto remaining = std::max(0.0, distance - limits.radius * 0.9);
    const auto target_speed = distance <= limits.radius ? 0.0 :
        std::min(limits.speed, std::sqrt(remaining) * std::sqrt(limits.acceleration));
    const auto dx = (distance == 0 ? 0 : sample.offset.x / distance) * target_speed - sample.relative_velocity.x;
    const auto dy = (distance == 0 ? 0 : sample.offset.y / distance) * target_speed - sample.relative_velocity.y;
    const auto error = std::hypot(dx, dy);
    if (!std::isfinite(error)) return {};
    if (error == 0) return {ApproachStatus::Steering, {}};
    const auto amplitude = std::min(error, limits.acceleration);
    return {ApproachStatus::Steering, {dx / error * amplitude, dy / error * amplitude}};
}

} // namespace agents
