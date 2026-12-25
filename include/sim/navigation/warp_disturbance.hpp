#pragma once

#include "sim/navigation/navigation_network.hpp"
#include "sim/physics/vec2.hpp"
#include <algorithm>
#include <optional>

namespace sim {

struct WarpDisturbance {
    travel::Tick delay{};
    Vec2 offset{};
};

// Условные параметры первого сценария. Обстановка в варпе и доступ фракций независимы.
// Оба отсчёта равномерны на [0, 1). Для пары ворот берём состояние слабейшей установки.
inline WarpDisturbance warp_disturbance(WarpConditions conditions, bool guided,
                                        std::optional<double> integrity, double encounter, double bearing) {
    const double instability = std::max(conditions.storm, 1 - conditions.stability);
    const double protection = integrity ? 1 - 0.75 * *integrity : 1;
    const double exposure = (guided ? 0.5 : 1.0) * protection;
    const double probability = (0.08 + 0.92 * instability) * exposure;
    if (encounter >= probability) return {};
    const double intensity = (0.25 + 0.75 * instability) * exposure;
    const auto delay = static_cast<travel::Tick>(8 * travel::ticks_per_second * intensity);
    return {delay, rotated(Vec2{600 * intensity, 0}, bearing * 6.283185307179586)};
}

} // namespace sim
