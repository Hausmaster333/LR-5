#pragma once

#include "sim/Physics.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

struct RgbColor {
    std::uint8_t red{255};
    std::uint8_t green{255};
    std::uint8_t blue{255};
};

enum class CelestialBodyType {
    Star,
    Planet,
    Satellite,
    AsteroidBelt
};

enum class NavigationBeaconType {
    Local,
    Interstellar
};

struct Orbit {
    double semi_major_axis{0.0};
    double eccentricity{0.0};
    double argument_of_periapsis{0.0};
    double initial_true_anomaly{0.0};
    double epoch{0.0};
};

struct CelestialBody {
    std::uint32_t id{0};
    std::string name;
    CelestialBodyType type{CelestialBodyType::Planet};
    std::optional<std::uint32_t> parent_body_id;
    double mass{0.0};
    double radius{0.0};
    Orbit orbit;
    RigidBody2D body;
    Vec2 previous_position;
    RgbColor color;
};

struct NavigationBeacon {
    std::uint32_t id{0};
    std::string name;
    std::uint32_t parent_body_id{0};
    NavigationBeaconType type{NavigationBeaconType::Local};
    Orbit orbit;
    RigidBody2D body;
    Vec2 previous_position;
    double activation_radius{0.0};
    double safe_exit_radius{0.0};
    bool jump_available{true};
};

struct StarSystem {
    std::uint32_t id{0};
    std::string name;
    Vec2 interstellar_position_ly;
    std::vector<CelestialBody> celestial_bodies;
    std::vector<NavigationBeacon> navigation_beacons;
};

class OrbitalMotionSystem {
public:
    void update(StarSystem& system, double time);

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

const CelestialBody* find_celestial_body(
    const StarSystem& system,
    std::uint32_t body_id
);

CelestialBody* find_celestial_body(
    StarSystem& system,
    std::uint32_t body_id
);

const NavigationBeacon* find_navigation_beacon(
    const StarSystem& system,
    std::uint32_t beacon_id
);

NavigationBeacon* find_navigation_beacon(
    StarSystem& system,
    std::uint32_t beacon_id
);

} // namespace sim
