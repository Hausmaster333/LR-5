#pragma once

#include "sim/world/universe.hpp"
#include "sim/world/world_registry.hpp"

namespace sim {

struct CelestialAppearance {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::string name;
    CelestialBodyType type;
    double radius;
    RgbColor color;
    PlanetEnvironment environment{};
};

struct BeaconParameters {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::string name;
    NavigationBeaconType type;
    double activation_radius;
    double safe_exit_radius;
    bool jump_available;
    std::vector<std::uint32_t> installations{};
};

struct LocalOrbit {
    using StableStorage = void;
    using SnapshotStorage = void;

    ecs::Entity parent;
    Orbit elements;
};

struct GateInstallation {
    using SnapshotStorage = void;

    double integrity{1};
    std::size_t berth{};
    bool intergalactic{};

    double diameter() const noexcept { return intergalactic ? 1200. : 480.; }

    Vec2 position(Vec2 beacon, Vec2 parent) const {
        // Отсчёт вдоль орбиты, с противоположной стороны от стоянки и доков.
        const auto radial = (beacon - parent).normalized();
        return beacon + perpendicular(radial) * (3200. + 1800. * berth);
    }
};

struct ParentBodyId {
    const std::uint32_t* id;

    explicit operator bool() const noexcept { return id != nullptr; }
    std::uint32_t operator*() const noexcept { return *id; }
    std::uint32_t value_or(std::uint32_t fallback) const noexcept { return id ? *id : fallback; }
    bool operator==(std::uint32_t other) const noexcept { return id && *id == other; }
};

template <bool ReadOnly>
struct CelestialView {
    const std::uint32_t& id;
    const std::string& name;
    const CelestialBodyType& type;
    ParentBodyId parent_body_id;
    const double& mass;
    ObjectField<ReadOnly, double>& radius;
    const Orbit& orbit;
    BodyView<ReadOnly> body;
    ObjectField<ReadOnly, Vec2>& previous_position;
    ObjectField<ReadOnly, double>& previous_angle;
    const RgbColor& color;
    const PlanetEnvironment& environment;
};

template <bool ReadOnly>
struct BeaconView {
    const std::uint32_t& id;
    const std::string& name;
    const std::uint32_t& parent_body_id;
    const NavigationBeaconType& type;
    const Orbit& orbit;
    BodyView<ReadOnly> body;
    ObjectField<ReadOnly, Vec2>& previous_position;
    ObjectField<ReadOnly, double>& previous_angle;
    const double& activation_radius;
    ObjectField<ReadOnly, double>& safe_exit_radius;
    const bool& jump_available;
    const std::vector<std::uint32_t>& installations;
};

using CelestialRead = CelestialView<true>;
using CelestialWrite = CelestialView<false>;
using BeaconRead = BeaconView<true>;
using BeaconWrite = BeaconView<false>;

struct WorldSystem {
    std::uint32_t id{};
    std::string name;
    Vec2 interstellar_position_ly;
    ObjectCollection<CelestialBody, CelestialView> celestial_bodies;
    ObjectCollection<NavigationBeacon, BeaconView> navigation_beacons;
    AsteroidFieldProfile asteroid_field;
    double last_asteroid_maintenance_time{};
    std::vector<OrbitalRegion> orbital_regions;

    WorldSystem() = default;
    WorldSystem(WorldRegistry& owner, StarSystem description);
    WorldSystem(WorldRegistry& owner, const WorldSystem& source);
};

struct WorldGalaxy {
    std::uint32_t id{};
    std::string name;
    Vec2 universe_position_ly;
    std::vector<WorldSystem> star_systems;
};

struct WorldUniverse {
    std::vector<WorldGalaxy> galaxies;
    NavigationNetwork navigation_network;

    WorldUniverse() = default;
    WorldUniverse(WorldRegistry& owner, Universe description);
    WorldUniverse(WorldRegistry& owner, const WorldUniverse& source);
};

const CelestialRead* find_celestial_body(const WorldSystem& system, std::uint32_t body_id);
CelestialWrite* find_celestial_body(WorldSystem& system, std::uint32_t body_id);

template <>
void ObjectCollection<CelestialBody, CelestialView>::publish(WorldRegistry&, ecs::Entity, CelestialBody);
template <>
template <>
CelestialWrite ObjectCollection<CelestialBody, CelestialView>::project<false>(WorldRegistry&, ecs::Entity);
template <>
template <>
CelestialRead ObjectCollection<CelestialBody, CelestialView>::project<true>(const WorldRegistry&, ecs::Entity);

template <>
void ObjectCollection<NavigationBeacon, BeaconView>::publish(WorldRegistry&, ecs::Entity, NavigationBeacon);
template <>
template <>
BeaconWrite ObjectCollection<NavigationBeacon, BeaconView>::project<false>(WorldRegistry&, ecs::Entity);
template <>
template <>
BeaconRead ObjectCollection<NavigationBeacon, BeaconView>::project<true>(const WorldRegistry&, ecs::Entity);

} // namespace sim
