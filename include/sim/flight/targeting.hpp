#pragma once

#include <cstdint>
#include <optional>

namespace sim {

class WorldRegistry;
struct Kinematics;

// Заимствование только на время расчёта. В захвате и ракете остаётся ID.
struct TargetMotion {
    const Kinematics& motion;
    bool gravitating;
};

std::optional<TargetMotion> track_target(const WorldRegistry& world, std::uint32_t actor,
    std::uint32_t system, std::optional<std::uint32_t> target);

} // namespace sim
