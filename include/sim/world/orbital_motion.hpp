#pragma once

#include "sim/world/star_system.hpp"
#include <span>
#include <vector>

namespace sim {

struct WorldSystem;

struct BodyOrbitSample {
    std::uint32_t id{};
    Vec2 position;
    Vec2 velocity;
};

struct OrbitCoefficients {
    double mean_motion{};
    double initial_mean_anomaly{};
    double axis_ratio{};
    double cosine{};
    double sine{};
};

struct BodyOrbitStep {
    std::size_t body{};
    std::optional<std::size_t> parent;
    OrbitCoefficients coefficients{};
};

class OrbitalMotionSystem {
public:
    void update(StarSystem& system, double time, std::span<const BodyOrbitSample> overrides = {});

    static bool valid_orbit(const Orbit& orbit, double parent_mass);
    static std::vector<BodyOrbitStep> build_order(const StarSystem& system);
    static std::vector<BodyOrbitStep> build_order(const WorldSystem& system);
    void update(StarSystem& system, double time, std::span<const BodyOrbitSample> overrides,
        std::span<const BodyOrbitStep> order);
    void update(WorldSystem& system, double time, std::span<const BodyOrbitSample> overrides,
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
