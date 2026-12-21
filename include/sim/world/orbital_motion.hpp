#pragma once

#include "sim/world/star_system.hpp"
#include <span>
#include <vector>

namespace sim {

struct BodyOrbitSample {
    std::uint32_t id{};
    Vec2 position;
    Vec2 velocity;
};

struct BodyOrbitStep {
    std::size_t body{};
    std::optional<std::size_t> parent;
};

class OrbitalMotionSystem {
public:
    void update(StarSystem& system, double time, std::span<const BodyOrbitSample> overrides = {});

    static bool valid_orbit(const Orbit& orbit, double parent_mass);
    static std::vector<BodyOrbitStep> build_order(const StarSystem& system);
    void update(StarSystem& system, double time, std::span<const BodyOrbitSample> overrides,
        std::span<const BodyOrbitStep> order);

    static Vec2 orbit_position(
        const Orbit& orbit,
        double parent_mass,
        double time
    );

    static Vec2 orbit_velocity(
        const Orbit& orbit,
        double parent_mass,
        double time
    );
};

} // namespace sim
