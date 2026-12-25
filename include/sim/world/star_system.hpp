#pragma once

#include "sim/physics/rigid_body.hpp"
#include "sim/world/orbit.hpp"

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
    Satellite
};

enum class NavigationBeaconType {
    Local,
    Interstellar
};

// Оценка нагрева на большой полуоси и доли покрытия, без расчёта климата.
struct PlanetEnvironment {
    double temperature_k{278};
    double water{0.5};
    double clouds{0.35};
    double volcanism{};
    bool giant{};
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
    PlanetEnvironment environment{};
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

enum class OrbitalRegionKind {
    PlanetaryRing,
    AsteroidBelt
};

// Границы отсчитываются от центра родительского тела в метрах.
struct OrbitalRegion {
    OrbitalRegionKind kind{};
    std::uint32_t parent_body_id{};
    double inner_radius_m{};
    double outer_radius_m{};
};

struct StarSystem {
    std::uint32_t id{0};
    std::string name;
    Vec2 interstellar_position_ly;
    std::vector<CelestialBody> celestial_bodies;
    std::vector<NavigationBeacon> navigation_beacons;
    AsteroidFieldProfile asteroid_field;
    double last_asteroid_maintenance_time{-1'000.0};
    std::vector<OrbitalRegion> orbital_regions;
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
