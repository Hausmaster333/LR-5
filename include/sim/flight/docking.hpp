#pragma once

#include "sim/physics/vec2.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

enum class DockClass {
    Small,
    Medium,
    Heavy
};

struct DockingReference {
    std::uint32_t station_id{0};
    std::size_t port_id{0};

    bool operator==(const DockingReference& other) const {
        return station_id == other.station_id && port_id == other.port_id;
    }

    bool operator!=(const DockingReference& other) const {
        return !(*this == other);
    }
};

struct DockingResult {
    bool success{false};
    bool docked{false};
    std::string error;
    bool assisting{false};
};

struct DockingSolution {
    bool has_port{false};
    std::uint32_t station_id{0};
    std::size_t port_id{0};
    double distance{0.0}; // Расстояние от кормы до порта, м
    double relative_speed{0.0}; // Относительная скорость порта, м/с
    double relative_angular_speed{0.0}; // Относительная угловая скорость, рад/с
    double orientation_error{0.0}; // Ошибка ориентации корпуса, рад
    bool can_dock{false};
};

} // namespace sim
