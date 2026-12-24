#pragma once

#include <ecs/entity.hpp>
#include "sim/flight/weapons.hpp"
#include "sim/physics/body_components.hpp"
#include "sim/world/asteroid.hpp"

#include <cstdint>
#include <optional>
#include <variant>

namespace sim {

class WorldRegistry;

struct MissileSeries {
    MissileType type;
    MissileSpecification specification;
};

struct ProjectileSeries {
    double mass;
    double radius;
    double lifetime;
    bool operator==(const ProjectileSeries&) const = default;
};

void instantiate(WorldRegistry& world, ecs::Entity root, const MissileSeries& model);
void instantiate(WorldRegistry& world, ecs::Entity root, const ProjectileSeries& model);

struct Identity {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::uint32_t id;
};

struct InSystem {
    std::uint32_t system;
    ecs::Entity frame{};
};

struct Docked {
    ecs::Entity station;
    std::size_t port;
};

struct InTransit {
    std::uint64_t transit_id;
    std::uint32_t departure;
};

struct Contained {
    ecs::Entity parent;
};

struct Location {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::variant<InSystem, Docked, InTransit, Contained> value;
};

struct AsteroidOrbit {
    using StableStorage = void;
    using SnapshotStorage = void;

    AsteroidMotion motion;
    ecs::Entity parent;
    Vec2 orbital_anchor;
    double anchor_time;
};

struct AsteroidShape {
    using StableStorage = void;
    using SnapshotStorage = void;

    double radius;
    double density;
    std::uint32_t geometry_seed;
};

struct AsteroidContacts {
    using StableStorage = void;
    using SnapshotStorage = void;

    double last_ship_hit_time;
    bool shield_affected;
};

struct MissileMotor {
    using StableStorage = void;
    using SnapshotStorage = void;

    double dry_mass;
    double initial_fuel_mass;
    double maximum_thrust;
    double specific_impulse;
    double actual_thrust;
};

struct MissileGuidance {
    using StableStorage = void;
    using SnapshotStorage = void;

    MissileType type;
    double seeker_range;
    double turn_rate;
    std::optional<std::uint32_t> target;
    GuidanceState guidance_state;
};

struct MunitionOwner {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::uint32_t id{};
};

struct MunitionLifetime {
    using StableStorage = void;
    using SnapshotStorage = void;

    double age;
    double lifetime;
};

struct MissileShape {
    using StableStorage = void;
    using SnapshotStorage = void;

    double collision_radius;
    bool heavy_sprite;
};

struct ProjectileShape {
    using StableStorage = void;
    using SnapshotStorage = void;

    double radius;
};

struct ObjectLife {
    using StableStorage = void;
    using SnapshotStorage = void;

    bool alive;
};

template <bool ReadOnly>
struct AsteroidView {
    const std::uint32_t& id;
    const std::uint32_t& current_system_id;
    BodyView<ReadOnly> body;
    ObjectField<ReadOnly, Vec2>& previous_position;
    ObjectField<ReadOnly, double>& previous_angle;
    ObjectField<ReadOnly, AsteroidMotion>& motion;
    const std::uint32_t& orbit_parent_body_id;
    ObjectField<ReadOnly, Vec2>& orbital_anchor;
    ObjectField<ReadOnly, double>& anchor_time;
    ObjectField<ReadOnly, double>& radius;
    ObjectField<ReadOnly, double>& density;
    ObjectField<ReadOnly, std::uint32_t>& geometry_seed;
    ObjectField<ReadOnly, double>& last_ship_hit_time;
    ObjectField<ReadOnly, bool>& shield_affected;
    ObjectField<ReadOnly, bool>& alive;
};

using AsteroidRead = AsteroidView<true>;
using AsteroidWrite = AsteroidView<false>;

template <bool ReadOnly>
struct MissileView {
    const std::uint32_t& id;
    const std::uint32_t& current_system_id;
    BodyView<ReadOnly> body;
    ObjectField<ReadOnly, Vec2>& previous_position;
    ObjectField<ReadOnly, double>& previous_angle;
    const std::uint32_t& owner_ship_id;
    ObjectField<ReadOnly, double>& dry_mass;
    const double& fuel_mass;
    ObjectField<ReadOnly, double>& initial_fuel_mass;
    ObjectField<ReadOnly, double>& maximum_thrust;
    ObjectField<ReadOnly, double>& specific_impulse;
    ObjectField<ReadOnly, double>& actual_thrust;
    ObjectField<ReadOnly, MissileType>& type;
    ObjectField<ReadOnly, double>& seeker_range;
    ObjectField<ReadOnly, double>& turn_rate;
    ObjectField<ReadOnly, std::optional<std::uint32_t>>& target;
    ObjectField<ReadOnly, GuidanceState>& guidance_state;
    ObjectField<ReadOnly, double>& age;
    ObjectField<ReadOnly, double>& lifetime;
    ObjectField<ReadOnly, double>& collision_radius;
    ObjectField<ReadOnly, bool>& heavy_sprite;
    ObjectField<ReadOnly, bool>& alive;

    double total_mass() const { return dry_mass + fuel_mass; }
    double mass_flow_at_full_thrust() const;
    bool can_track(const Vec2& position) const;
};

using MissileRead = MissileView<true>;
using MissileWrite = MissileView<false>;

template <bool ReadOnly>
struct ProjectileView {
    const std::uint32_t& id;
    const std::uint32_t& current_system_id;
    BodyView<ReadOnly> body;
    ObjectField<ReadOnly, Vec2>& previous_position;
    ObjectField<ReadOnly, double>& previous_angle;
    const std::uint32_t& owner_ship_id;
    ObjectField<ReadOnly, double>& age;
    ObjectField<ReadOnly, double>& lifetime;
    ObjectField<ReadOnly, double>& radius;
    ObjectField<ReadOnly, bool>& alive;
};

using ProjectileRead = ProjectileView<true>;
using ProjectileWrite = ProjectileView<false>;

} // namespace sim

#include "sim/world/dynamic_objects.tpp"
