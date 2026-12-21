#pragma once

#include "sim/physics/vec2.hpp"

namespace sim {

// Проверяет пересечение движущейся окружности с центром относительных координат
bool swept_relative_circle_hit(
    const Vec2& relative_start,
    const Vec2& relative_end,
    double combined_radius
);

} // namespace sim
