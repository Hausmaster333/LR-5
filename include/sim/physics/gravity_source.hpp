#pragma once

#include "sim/physics/vec2.hpp"
#include <string>
#include <cstdint>

namespace sim {

struct GravitySource {
    std::string name;
    Vec2 position{}; // Положение центра, м
    Vec2 velocity{}; // Барицентрическая скорость, м/с
    Vec2 previous_position{};
    double mass{0.0}; // кг
    double radius{0.0}; // м
    bool enabled{true};
    std::uint32_t body_id{};
};

} // namespace sim
