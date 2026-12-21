#include "sim/physics/collision_geometry.hpp"

#include <cmath>

namespace sim {

// Ищет ближайшую точку отрезка к центру
Vec2 closest_relative_segment_point(const sim::Vec2& start, const sim::Vec2& end) {
    const sim::Vec2 segment = end - start;
    const double segment_length_squared = segment.length_squared();

    if (segment_length_squared <= 1e-12) {
        return start;
    }

    const double parameter = clamp(
        -dot(start, segment) / segment_length_squared,
        0.0,
        1.0
    );

    return start + segment * parameter;
}

// Ищет первый вход отрезка в окружность
std::optional<double> segment_circle_entry(
    const sim::Vec2& start,
    const sim::Vec2& end,
    double radius
) {
    if (start.length_squared() <= radius * radius) {
        return 0.0;
    }

    const sim::Vec2 delta = end - start;
    const double a = delta.length_squared();

    if (a <= 1e-12) {
        return std::nullopt;
    }

    const double b = 2.0 * dot(start, delta);
    const double c = start.length_squared() - radius * radius;
    const double discriminant = b * b - 4.0 * a * c;

    if (discriminant < 0.0) {
        return std::nullopt;
    }

    const double root = std::sqrt(discriminant);
    const double first = (-b - root) / (2.0 * a);
    const double second = (-b + root) / (2.0 * a);

    if (first >= 0.0 && first <= 1.0) {
        return first;
    }

    if (second >= 0.0 && second <= 1.0) {
        return second;
    }

    return std::nullopt;
}
// Проверяет непрерывное пересечение кругов
bool swept_relative_circle_hit(
    const sim::Vec2& relative_start,
    const sim::Vec2& relative_end,
    double combined_radius
) {
    return closest_relative_segment_point(relative_start, relative_end).length_squared() <= combined_radius * combined_radius;
}

} // namespace sim
