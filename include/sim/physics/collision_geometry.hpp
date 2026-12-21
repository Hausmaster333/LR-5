#pragma once

#include "sim/physics/vec2.hpp"

#include <optional>

namespace sim {

Vec2 closest_relative_segment_point(const Vec2& start, const Vec2& end);
std::optional<double> segment_circle_entry(const Vec2& start, const Vec2& end, double radius);

// Проверяет пересечение движущейся окружности с центром относительных координат
bool swept_relative_circle_hit(
    const Vec2& relative_start,
    const Vec2& relative_end,
    double combined_radius
);

} // namespace sim
