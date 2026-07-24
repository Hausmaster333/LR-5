#pragma once

#include "sim/Physics.hpp"
#include "sim/SimulationTypes.hpp"
#include "sim/World.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

// Хитбокс станции
struct StationCollider {
    Vec2 local_center{}; // Координаты центра, м
    double radius{0.0}; // Радиус, м
};

// Содержит геометрию и состояние стыковочного дока
struct DockingPort {
    std::size_t id{0};
    std::string name;
    DockClass dock_class{DockClass::Small};
    Vec2 local_position{}; // Положение в координатах станции, м
    Vec2 outward_normal{1.0, 0.0}; // Внешняя нормаль направления стыковки
    double maximum_ship_length{80.0}; // Допустимая длина корабля, м
    double corridor_half_width{16.0};  // Полуширина безопасного прохода, м
    double corridor_length{120.0}; // Длина безопасного прохода, м
    std::optional<std::uint32_t> occupied_ship;
};

struct OrbitalStation {
    std::uint32_t id{0};
    std::string name;
    StationClass station_class{StationClass::SaturnComplex};
    std::uint32_t current_system_id{0};
    std::uint32_t orbit_parent_body_id{0};
    Orbit target_orbit;
    RigidBody2D body;
    Vec2 previous_position{};
    Vec2 center_of_mass_offset{}; // Смещение центра масс от центра конструкции
    double dry_mass{constants::station_dry_mass}; // Сухая масса, кг
    double stationkeeping_fuel_mass{constants::stationkeeping_fuel}; // Топливо коррекции, кг
    double width{constants::station_width}; // Ширина, м
    double height{constants::station_height}; // Высота, м
    double shield_radius{constants::station_shield_radius}; // Радиус силового щита, м
    bool stationkeeping_enabled{true};
    StationTelemetry telemetry;
    std::vector<StationCollider> colliders; // Круги конструкции станции
    std::vector<DockingPort> ports;

    double base_mass() const { return dry_mass + stationkeeping_fuel_mass; }
    // Вычисляет мировой конструктивный центр по положению общего центра масс
    Vec2 structural_origin() const { return body.position - sim::rotated(center_of_mass_offset, body.angle); }
    // Переводит локальную точку станции в мировые координаты
    Vec2 world_point(const Vec2& local_point) const { return structural_origin() + sim::rotated(local_point, body.angle); }
    // Поворачивает локальное направление в мировую систему
    Vec2 world_direction(const Vec2& local_direction) const { return sim::rotated(local_direction, body.angle).normalized(); };
};

} // namespace sim
