#pragma once

#include "sim/models/prototype_catalog.hpp"
#include "sim/physics/body_components.hpp"
#include "sim/world/orbit.hpp"

namespace sim {

struct StationPlacement {
    std::uint32_t orbit_parent{};
    Orbit target_orbit;
    bool stationkeeping{};
};

struct MunitionPlacement {
    std::uint32_t owner{};
    std::optional<std::uint32_t> target;
};

struct ModelPlacement {
    PrototypeId model;
    std::uint32_t id{};
    std::uint32_t system{};
    Vec2 position;
    Vec2 velocity;
    double angle{};
    double angular_velocity{};
    std::optional<double> fuel;
    std::optional<StationPlacement> station{};
    std::optional<MunitionPlacement> munition{};
    std::optional<double> hit_points{};
    std::optional<std::string> name{};
};

template <class T>
struct ModuleIndex {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::vector<ecs::Entity> entities;
};

struct MountedModules {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::vector<ecs::Entity> children;
};

struct PrototypeRef {
    using SnapshotStorage = void;
    PrototypeId id;
};

struct AssemblyResource {
    ecs::Entity entity;
    Vec2 position;
};

struct ResourceTotals {
    double fuel{};
    double capacity{};
    std::uint64_t cargo_lots{};
    std::uint64_t cargo_capacity{};
};

struct AssemblyResources {
    using StableStorage = void;
    using SnapshotStorage = void;
    ResourceTotals totals;
    std::vector<AssemblyResource> tanks;
    std::vector<AssemblyResource> holds;
};

struct AssemblyMass {
    using StableStorage = void;
    using SnapshotStorage = void;

    Vec2 center;
    MassDefinition dry;
    MassDefinition unloaded{};
    double center_radius{};

    Vec2 world_point(const Kinematics& motion, Vec2 local) const {
        return motion.position + rotated(local - center, motion.angle);
    }
};

struct MassMoments {
    double mass{};
    Vec2 first;
    double inertia{};

    void add(MassDefinition part, Vec2 offset = {}, double angle = 0);
    MassDefinition properties() const;
};

void refresh_assembly(WorldRegistry& world, ecs::Entity root);
double consume_fuel(WorldRegistry& world, ecs::Entity root, double requested);
void set_assembly_fuel(WorldRegistry& world, ecs::Entity root, double quantity);
bool set_assembly_cargo(WorldRegistry& world, ecs::Entity root, std::uint64_t lots);

} // namespace sim
