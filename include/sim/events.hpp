#pragma once

#include "sim/physics/vec2.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

enum class SimulationEventType {
    ShieldImpact, // Астероид коснулся силового щита
    StationImpact, // Астероид ударил конструкцию станции
    AsteroidDestroyed, // Астероид уничтожен
    SpacecraftDestroyed, // Корабль потерял все очки прочности
    CelestialImpact // Объект столкнулся с Сатурном или Паном
};

struct SimulationEvent {
    SimulationEventType type{SimulationEventType::ShieldImpact};
    std::uint32_t current_system_id{0};
    Vec2 position{}; // Место события, м
    Vec2 velocity{}; // Скорость источника, м/с
    std::uint32_t entity_id{0};
};

} // namespace sim
