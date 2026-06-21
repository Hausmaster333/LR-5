#pragma once

#include <algorithm>
#include <cmath>

namespace sim {

struct Vec2 {
    double x{0.0};
    double y{0.0};

    constexpr Vec2() = default;
    constexpr Vec2(double xValue, double yValue) : x(xValue), y(yValue) {}

    constexpr Vec2 operator+(const Vec2& rhs) const { return {x + rhs.x, y + rhs.y}; }
    constexpr Vec2 operator-(const Vec2& rhs) const { return {x - rhs.x, y - rhs.y}; }
    constexpr Vec2 operator-() const { return {-x, -y}; }
    constexpr Vec2 operator*(double scalar) const { return {x * scalar, y * scalar}; }
    constexpr Vec2 operator/(double scalar) const { return {x / scalar, y / scalar}; }

    Vec2& operator+=(const Vec2& rhs) { x += rhs.x; y += rhs.y; return *this; }
    Vec2& operator-=(const Vec2& rhs) { x -= rhs.x; y -= rhs.y; return *this; }
    Vec2& operator*=(double scalar) { x *= scalar; y *= scalar; return *this; }
    Vec2& operator/=(double scalar) { x /= scalar; y /= scalar; return *this; }

    double lengthSquared() const { return x * x + y * y; }
    double length() const { return std::sqrt(lengthSquared()); }

    Vec2 normalized() const {
        const double len = length();
        return len > 1e-12 ? *this / len : Vec2{};
    }
};

constexpr Vec2 operator*(double scalar, const Vec2& vector) { return vector * scalar; }
constexpr double dot(const Vec2& lhs, const Vec2& rhs) { return lhs.x * rhs.x + lhs.y * rhs.y; }
constexpr double cross(const Vec2& lhs, const Vec2& rhs) { return lhs.x * rhs.y - lhs.y * rhs.x; }
constexpr Vec2 perpendicular(const Vec2& value) { return {-value.y, value.x}; }

inline Vec2 rotated(const Vec2& value, double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return {value.x * c - value.y * s, value.x * s + value.y * c};
}

inline double clamp(double value, double minimum, double maximum) {
    return std::max(minimum, std::min(value, maximum));
}

inline double normalizeAngle(double angle) {
    constexpr double pi = 3.14159265358979323846;
    constexpr double twoPi = 2.0 * pi;
    angle = std::fmod(angle + pi, twoPi);
    if (angle < 0.0) angle += twoPi;
    return angle - pi;
}

} // namespace sim

