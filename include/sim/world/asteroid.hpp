#pragma once

#include "sim/physics/rigid_body.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

enum class AsteroidMotion {
    Static, // Движение по заранее заданной круговой орбите.
    Inertial, // Прямолинейное движение без гравитации.
    Gravitating // Свободное движение под действием гравитации.
};

struct Asteroid { // Состояние астероида
    std::uint32_t id{0};
    std::uint32_t current_system_id{0};
    AsteroidMotion motion{AsteroidMotion::Static}; // Закон движения
    RigidBody2D body;
    Vec2 previous_position{};
    std::uint32_t orbit_parent_body_id{0}; // Тело, относительно которого задана кинематическая орбита
    Vec2 orbital_anchor{}; // Начальный радиус-вектор орбиты
    double anchor_time{0.0}; // Время начала заданной орбиты, с
    double radius{10.0}; // Радиус, м
    double density{1000.0}; // Плотность, кг/м^3
    double last_ship_hit_time{-1000.0}; // Время последнего учтённого удара.
    std::uint32_t geometry_seed{0}; // Seed геометрии
    bool alive{true};
    bool shield_affected{false};
};

} // namespace sim
