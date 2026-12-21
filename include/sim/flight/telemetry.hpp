#pragma once

#include "sim/world/orbital_elements.hpp"
#include "sim/physics/rigid_body.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

struct Telemetry {
    std::uint32_t ship_id{};
    std::uint32_t system_id{};
    double sample_time{}; // Момент измерения до интеграции.
    bool available() const noexcept { return ship_id != 0; }

    Vec2 net_force{}; // Суммарная сила с гравитацией, Н
    Vec2 acceleration{}; // Полное ускорение, м/с^2
    Vec2 gravity_acceleration{}; // Суммарное гравитационное ускорение, м/с^2
    double net_torque{0.0}; // Суммарный момент, Н*м
    double angular_acceleration{0.0}; // Угловое ускорение, рад/с^2
    double central_thrust{0.0}; // Тяга основной группы, Н
    double left_thrust{0.0}; // Тяга левой группы, Н
    double right_thrust{0.0}; // Тяга правой группы, Н
    double retro_thrust{0.0}; // Суммарная реверсивная тяга, Н
    double circular_speed{0.0}; // Локальная круговая скорость, м/с
    double circular_velocity_error{0.0}; // Отклонение от неё, м/с
};

} // namespace sim
