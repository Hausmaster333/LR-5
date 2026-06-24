#pragma once

#include <algorithm>
#include <cmath>

namespace sim {

struct Vec2 {
    double x{0.0};
    double y{0.0};

    constexpr Vec2() = default;
    constexpr Vec2(double x_value, double y_value) : x(x_value), y(y_value) {}

    constexpr Vec2 operator+(const Vec2& right) const { return {x + right.x, y + right.y}; }
    constexpr Vec2 operator-(const Vec2& right) const { return {x - right.x, y - right.y}; }
    constexpr Vec2 operator-() const { return {-x, -y}; }
    constexpr Vec2 operator*(double scalar) const { return {x * scalar, y * scalar}; }
    constexpr Vec2 operator/(double scalar) const { return {x / scalar, y / scalar}; }

    Vec2& operator+=(const Vec2& right) {
        x += right.x;
        y += right.y;
        return *this;
    }

    Vec2& operator-=(const Vec2& right) {
        x -= right.x;
        y -= right.y;
        return *this;
    }

    Vec2& operator*=(double scalar) {
        x *= scalar;
        y *= scalar;
        return *this;
    }

    Vec2& operator/=(double scalar) {
        x /= scalar;
        y /= scalar;
        return *this;
    }

    double length_squared() const { return x * x + y * y; }
    double length() const { return std::sqrt(length_squared()); }

    Vec2 normalized() const {
        const double vector_length = length();
        return vector_length > 1e-12 ? *this / vector_length : Vec2{};
    }
};

constexpr Vec2 operator*(double scalar, const Vec2& vector) { return vector * scalar; }

constexpr double dot(const Vec2& left, const Vec2& right) {
    return left.x * right.x + left.y * right.y;
}

constexpr double cross(const Vec2& left, const Vec2& right) {
    return left.x * right.y - left.y * right.x;
}

constexpr Vec2 perpendicular(const Vec2& value) { return {-value.y, value.x}; }

inline Vec2 rotated(const Vec2& value, double angle) {
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);

    return {
        value.x * cosine - value.y * sine,
        value.x * sine + value.y * cosine
    };
}

inline double clamp(double value, double minimum, double maximum) {
    return std::max(minimum, std::min(value, maximum));
}

inline double normalize_angle(double angle) {
    constexpr double pi = 3.14159265358979323846;
    constexpr double two_pi = 2.0 * pi;

    angle = std::fmod(angle + pi, two_pi);
    if (angle < 0.0) {
        angle += two_pi;
    }

    return angle - pi;
}

} // namespace sim