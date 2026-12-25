#pragma once

#include "sim/physics/constants.hpp"
#include "sim/world/orbital_elements.hpp"
#include "sim/physics/rigid_body.hpp"
#include "sim/flight/docking.hpp"
#include "sim/world/star_system.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {



enum class StationkeepingState {
    Off, // Коррекция отключена пользователем
    Idle, // Ошибки находятся внутри мёртвой зоны
    Correcting // Двигатели исправляют орбиту станции
};

struct StationTelemetry {
    StationkeepingState stationkeeping_state{StationkeepingState::Idle}; // Режим коррекции
    Vec2 stationkeeping_force{}; // Сила орбитальной коррекции, Н
    double stationkeeping_mass_flow{0.0}; // Расход топлива коррекции, кг/с
    double attitude_control_torque{0.0}; // Момент стабилизации, Н·м
    double attitude_control_mass_flow{0.0}; // Расход топлива стабилизации, кг/с
    OrbitalElements orbit{};
};

using StationCollider = CircleCollider;

struct DockingPort {
    std::size_t id{0};
    std::string name;
    Vec2 local_position{}; // Положение в координатах станции, м
    Vec2 outward_normal{1.0, 0.0}; // Внешняя нормаль направления стыковки
    double maximum_ship_length{80.0}; // Допустимая длина корабля, м
    double corridor_half_width{16.0};  // Полуширина безопасного прохода, м
    double corridor_length{120.0}; // Длина безопасного прохода, м
    std::optional<std::uint32_t> occupied_ship;

    bool accepts_length(double length) const noexcept {
        return length > 0 && length <= maximum_ship_length;
    }
};

} // namespace sim
