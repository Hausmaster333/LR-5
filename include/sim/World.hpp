#pragma once

#include "sim/Physics.hpp"

#include <cstddef>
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

struct AsteroidFieldProfile {
    std::size_t target_population{60};
    std::size_t maximum_population{80};
    double minimum_radius{7.0};
    double maximum_radius{22.0};
    double minimum_density{700.0};
    double maximum_density{3'000.0};
    double minimum_added_speed{8.0};
    double maximum_added_speed{45.0};
    double static_share{1.0 / 3.0};
    double inertial_share{1.0 / 3.0};
    double gravitating_share{1.0 / 3.0};
    double minimum_spawn_distance{1'000.0};
    double maximum_spawn_distance{12'000.0};
    double cleanup_distance{25'000.0};
    double maximum_visible_radius{8'000.0};
    double maintenance_interval{0.5};
    std::size_t maximum_spawn_per_update{4};
};

struct StarSystem {
    std::uint32_t id{0};
    std::string name;
    Vec2 interstellar_position_ly;
    std::vector<CelestialBody> celestial_bodies;
    std::vector<NavigationBeacon> navigation_beacons;
    AsteroidFieldProfile asteroid_field;
    double last_asteroid_maintenance_time{-1'000.0};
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
