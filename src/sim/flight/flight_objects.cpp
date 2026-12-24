#include "sim/flight/flight_objects.hpp"

namespace sim {

void instantiate(WorldRegistry& world, ecs::Entity root, const CollisionShape& shape) {
    world.emplace<CollisionShape>(root, shape);
}

void instantiate(WorldRegistry& world, ecs::Entity root, const DockingPorts& ports) {
    world.emplace<DockingPorts>(root, DockingPorts{ports.ports});
}

void instantiate(WorldRegistry& world, ecs::Entity root, const Hull& hull) {
    world.emplace<Hull>(root, hull);
}

void instantiate(WorldRegistry& world, ecs::Entity root, const ArmamentDefinition& model) {
    world.emplace<Ammunition>(root, model.ammunition);
    world.emplace<WeaponLoadout>(root, model.weapons);
    world.emplace<WeaponsControl>(root, model.controls);
}

void instantiate(WorldRegistry& world, ecs::Entity root, const WarpDefinition& model) {
    world.emplace<WarpDriveSettings>(root, model.settings);
    world.emplace<EnergyStorage>(root, model.energy);
}

void instantiate(WorldRegistry& world, ecs::Entity module, const LauncherDefinition& definition) {
    world.emplace<MissileLauncher>(module, MissileLauncher{definition});
}

std::optional<WeaponPlatform> weapon_platform(WorldRegistry& world, ecs::Entity root) {
    auto* controls = world.try_get<WeaponsControl>(root);
    if (!controls) return std::nullopt;
    const auto* sensors = world.try_get<SensorCoverage>(root);
    const auto* turrets = world.try_get<ModuleIndex<TurretAim>>(root);
    static const std::vector<ecs::Entity> none;
    return WeaponPlatform{
        world.identity_of(root), {world.get<Location>(root), world}, WorldRegistry::body<false>(world, root),
        world.get<PreviousTransform>(root).position, world.get<AssemblyMass>(root), {world, root},
        world.get<WeaponLoadout>(root), world.get<Ammunition>(root), *controls,
        world.get<TargetLock>(root).selected_target, sensors ? sensors->target_acquisition_range : 0,
        {world, turrets ? turrets->entities : none}
    };
}

void refresh_sensors(WorldRegistry& world, ecs::Entity root) {
    auto& coverage = world.get<SensorCoverage>(root);
    coverage = {};
    auto include = [&](ecs::Entity source) {
        const auto* sensor = world.try_get<Sensors>(source);
        if (!sensor || !sensor->enabled) return;
        coverage.radar_range = std::max(coverage.radar_range, sensor->radar_range);
        coverage.target_acquisition_range = std::max(coverage.target_acquisition_range, sensor->target_acquisition_range);
    };
    include(root);
    if (const auto* modules = world.try_get<ModuleIndex<Sensors>>(root)) {
        for (auto source : modules->entities) include(source);
    }
}

void instantiate(WorldRegistry& world, ecs::Entity root, const Sensors& model) {
    world.emplace<Sensors>(root, model);
}

void instantiate(WorldRegistry& world, ecs::Entity root, const OrbitControlDefinition&) {
    world.emplace<StationOrbit>(root, StationOrbit{ecs::null_entity, {}, false, {}});
}

// В журнал попадают только новые публикации. Заимствованные серии остаются в каталоге.
class ModelPublication {
    private:
        PrototypeCatalog& catalog;
        std::vector<ecs::Entity> created;

    public:
        explicit ModelPublication(PrototypeCatalog& owner) : catalog(owner) {}
        ModelPublication(const ModelPublication&) = delete;
        ModelPublication& operator=(const ModelPublication&) = delete;

        PrototypeId add(PrototypeBuilder&& draft) {
            created.emplace_back(ecs::null_entity);
            try {
                auto id = catalog.publish(std::move(draft));
                created.back() = id.key;
                return id;
            } catch (...) {
                created.pop_back();
                throw;
            }
        }

        ~ModelPublication() {
            while (!created.empty()) {
                catalog.data.destroy(created.back());
                created.pop_back();
            }
        }

        PrototypeId commit(PrototypeBuilder&& root) {
            auto result = catalog.publish(std::move(root));
            created.clear();
            return result;
        }
};

namespace {

void mount_model(ModelPublication& batch, PrototypeCatalog& catalog, PrototypeBuilder& root, MountPoints& mounts,
    auto definition, MountKind kind, Vec2 position = {}) {
    auto slot = std::to_string(mounts.slots.size());
    auto part = catalog.create(slot);
    part.emplace<ModuleDefinition>(ModuleDefinition{kind, {}, {}});
    part.emplace<decltype(definition)>(std::move(definition));
    mounts.slots.push_back({slot, kind, position, 0, {}, {}, {}});
    root.mount(std::move(slot), batch.add(std::move(part)));
}

PrototypeId define_missile_series(ModelPublication& batch, PrototypeCatalog& catalog, MissileType type, const MissileSpecification& spec) {
    for (const auto& model : catalog.matching<MissileSeries>()) {
        const auto& series = *catalog.try_get<MissileSeries>(model);
        if (series.type == type && series.specification == spec) return model;
    }
    auto model = catalog.create(type == MissileType::Standard ? "Missile" : "Homing missile");
    const auto dry = spec.dry_mass();
    model.emplace<MissileSeries>(type, spec);
    model.emplace<MassDefinition>(dry, Vec2{}, 0.5 * dry * spec.collision_radius * spec.collision_radius);
    MountPoints mounts;
    if (spec.fuel_mass > 0) mount_model(batch, catalog, model, mounts, FuelDefinition{spec.fuel_mass}, MountKind::Tank);
    model.emplace<MountPoints>(std::move(mounts));
    return batch.add(std::move(model));
}

PrototypeId define_projectile_series(ModelPublication& batch, PrototypeCatalog& catalog, const RailgunSpecification& spec) {
    const ProjectileSeries series{spec.projectile_mass, spec.projectile_radius, spec.projectile_lifetime};
    for (const auto& model : catalog.matching<ProjectileSeries>()) {
        if (*catalog.try_get<ProjectileSeries>(model) == series) return model;
    }
    auto model = catalog.create("Railgun projectile");
    model.emplace<ProjectileSeries>(series);
    model.emplace<MassDefinition>(series.mass, Vec2{}, 0.5 * series.mass * series.radius * series.radius);
    return batch.add(std::move(model));
}

}

PrototypeId define_spacecraft_model(PrototypeCatalog& catalog, const Spacecraft& ship) {
    ModelPublication batch(catalog);
    auto model = catalog.create(ship.name.empty() ? "Spacecraft" : ship.name);
    model.emplace<MassDefinition>(ship.dry_mass, Vec2{},
        ship.dry_mass * (ship.length * ship.length + ship.width * ship.width) / 12.0);
    model.emplace<Hull>(ship.name, ship.length, ship.width, ship.bounding_radius);
    model.emplace<Appearance>(ship.spacecraft_class);
    model.emplace<CollisionShape>(ship.colliders);
    model.emplace<HealthDefinition>(ship.maximum_hit_points, ship.impact_energy_per_hit_point);
    MountPoints mounts;
    if (ship.warp_capable) {
        mount_model(batch, catalog, model, mounts, WarpDefinition{
            {ship.warp_drive.opening_duration, ship.warp_drive.exit_duration, ship.warp_drive.cooldown_duration,
                ship.warp_drive.preparation_duration, ship.warp_drive.transit_duration},
            {ship.warp_energy_j}
        }, MountKind::WarpDrive);
    }
    if (ship.radar_range || ship.target_acquisition_range) {
        model.emplace<Sensors>(Sensors{ship.radar_range, ship.target_acquisition_range});
    }
    WeaponLoadout weapons{};
    if (ship.standard_ammo > 0) weapons.standard_series =
        define_missile_series(batch, catalog, MissileType::Standard, ship.standard_missile);
    if (ship.homing_ammo > 0) weapons.homing_series =
        define_missile_series(batch, catalog, MissileType::Homing, ship.homing_missile);
    if (ship.railgun_ammo > 0) weapons.railgun_series =
        define_projectile_series(batch, catalog, ship.railgun);
    if (ship.standard_ammo || ship.homing_ammo || ship.railgun_ammo || !ship.turrets.empty()) {
        weapons.standard_missile = ship.standard_ammo ? ship.standard_missile : MissileSpecification{0, 0, 0, 0, 0, 0, 0, 0, false};
        weapons.homing_missile = ship.homing_ammo ? ship.homing_missile : MissileSpecification{0, 0, 0, 0, 0, 0, 0, 0, false};
        weapons.railgun = ship.railgun_ammo || !ship.turrets.empty() ? ship.railgun : RailgunSpecification{0, 0, 0, 0, 0};
        model.emplace<ArmamentDefinition>(ArmamentDefinition{
            {ship.standard_ammo, ship.homing_ammo, ship.railgun_ammo}, std::move(weapons),
            {ship.weapon_cooldown, ship.next_missile_hatch, ship.next_turret, ship.selected_weapon}
        });
    }
    if (ship.standard_ammo || ship.homing_ammo) {
        for (const auto& mount : ship.launchers) {
            mount_model(batch, catalog, model, mounts, mount.launcher, MountKind::Launcher, mount.position);
        }
    }
    for (const auto& engine : ship.engines) {
        mount_model(batch, catalog, model, mounts, EngineSpecification{
            engine.name, engine.role, engine.maximum_thrust, engine.specific_impulse,
            engine.maximum_gimbal, engine.reverse_capable, engine.reverse_thrust_factor
        }, MountKind::Engine, engine.local_position);
    }
    for (const auto& turret : ship.turrets) {
        mount_model(batch, catalog, model, mounts, TurretSpecification{turret.maximum_turn_rate},
            MountKind::Turret, turret.local_position);
    }
    if (ship.maximum_fuel_mass > 0) {
        mount_model(batch, catalog, model, mounts, FuelDefinition{ship.maximum_fuel_mass}, MountKind::Tank);
    }
    if (ship.cargo_capacity_lots > 0) {
        mount_model(batch, catalog, model, mounts, CargoDefinition{ship.cargo_capacity_lots, 0}, MountKind::Cargo);
    }
    model.emplace<MountPoints>(std::move(mounts));
    return batch.commit(std::move(model));
}

PrototypeId define_station_model(PrototypeCatalog& catalog, const OrbitalStation& station) {
    ModelPublication batch(catalog);
    auto model = catalog.create(station.name.empty() ? "Orbital station" : station.name);
    model.emplace<MassDefinition>(station.dry_mass, station.center_of_mass_offset,
        station.dry_mass * (station.width * station.width + station.height * station.height) / 12.0);
    auto ports = station.ports;
    for (auto& port : ports) port.occupied_ship.reset();
    model.emplace<Hull>(station.name, station.height, station.width, std::hypot(station.width, station.height) * 0.5);
    model.emplace<OrbitControlDefinition>(station.shield_radius);
    model.emplace<CollisionShape>(station.colliders);
    model.emplace<DockingPorts>(std::move(ports));
    MountPoints mounts;
    if (station.stationkeeping_fuel_mass > 0) {
        mount_model(batch, catalog, model, mounts, FuelDefinition{station.stationkeeping_fuel_mass}, MountKind::Tank);
    }
    model.emplace<MountPoints>(std::move(mounts));
    return batch.commit(std::move(model));
}

template <bool ReadOnly>
static FlightState<ReadOnly> project_flight(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    const auto& identity = owner.template get<Identity>(entity);
    auto& location = owner.template get<Location>(entity);
    auto& previous = owner.template get<PreviousTransform>(entity);
    auto& hull = owner.template get<Hull>(entity);
    auto& collision_shape = owner.template get<CollisionShape>(entity);
    auto& health = owner.template get<Health>(entity);
    const auto& mass = owner.template get<AssemblyMass>(entity);
    const auto& totals = owner.template get<AssemblyResources>(entity).totals;
    static const double empty_energy{};
    static const WarpDriveSettings no_warp{};
    const auto* drives = owner.template try_get<ModuleIndex<WarpDriveSettings>>(entity);
    const auto drive = drives ? drives->entities.front() : ecs::null_entity;
    auto* energy = owner.template try_get<EnergyStorage>(drive);
    const auto* warp_settings = owner.template try_get<WarpDriveSettings>(drive);
    const auto& warp_drive_settings = warp_settings ? *warp_settings : no_warp;
    auto& target_lock = owner.template get<TargetLock>(entity);
    auto& docking_assist = owner.template get<FlightControl>(entity);
    auto& warp_execution = owner.template get<WarpExecution>(entity);
    return {
        identity.id, {location, owner}, WorldRegistry::body<ReadOnly>(owner, entity), previous.position,
        previous.angle,
        hull.length, hull.bounding_radius, collision_shape.colliders,
        health.hit_points, health.maximum_hit_points, health.impact_energy_per_hit_point,
        totals.fuel, totals.capacity,
        energy ? energy->warp_energy_j : empty_energy,
        target_lock.selected_target,
        docking_assist.docking_assist,
        {location, owner},
        {warp_execution, location, warp_drive_settings},
        location, mass, {owner, entity}, warp_settings ? energy : nullptr, owner.template try_get<Health>(drive)
    };
}

FlightWrite flight_state(WorldRegistry& world, ecs::Entity root, const FlightRead& read) {
    return {project_flight<false>(world, root), read};
}

template <bool ReadOnly>
static SpacecraftView<ReadOnly> project_spacecraft(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    auto& hull = owner.template get<Hull>(entity);
    const auto& totals = owner.template get<AssemblyResources>(entity).totals;
    static const Ammunition empty_ammo{};
    static const WeaponLoadout no_weapons{
        {0, 0, 0, 0, 0, 0, 0, 0, false}, {0, 0, 0, 0, 0, 0, 0, 0, false},
        {0, 0, 0, 0, 0}, {}, {}, {}
    };
    static const WeaponsControl no_controls{};
    static const SensorCoverage no_sensors{};
    const auto* ammunition = owner.template try_get<Ammunition>(entity);
    const auto* weapon_loadout = owner.template try_get<WeaponLoadout>(entity);
    auto* control = owner.template try_get<WeaponsControl>(entity);
    const auto* sensors = owner.template try_get<SensorCoverage>(entity);
    const auto& ammo = ammunition ? *ammunition : empty_ammo;
    const auto& weapons = weapon_loadout ? *weapon_loadout : no_weapons;
    const auto& controls = control ? *control : no_controls;
    const auto& radar = sensors ? *sensors : no_sensors;
    auto& equipment = owner.template get<Propulsion>(entity);
    const auto* turrets = owner.template try_get<ModuleIndex<TurretAim>>(entity);
    static const std::vector<ecs::Entity> none;
    return {
        project_flight<ReadOnly>(owner, entity), owner.template get<Appearance>(entity).style,
        hull.name, hull.width, owner.template get<AssemblyMass>(entity).dry.mass,
        totals.cargo_capacity, totals.cargo_lots,
        ammo.standard_ammo, ammo.homing_ammo, ammo.railgun_ammo,
        weapons.standard_missile, weapons.homing_missile, weapons.railgun,
        controls.weapon_cooldown, controls.next_missile_hatch, controls.next_turret,
        controls.selected_weapon,
        radar.radar_range, radar.target_acquisition_range,
        {owner, equipment.engines}, {owner, turrets ? turrets->entities : none}, weapons, equipment.engine_work, control
    };
}

template <>
template <>
SpacecraftWrite ObjectCollection<Spacecraft, SpacecraftView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_spacecraft<false>(owner, entity);
}

template <>
template <>
SpacecraftRead ObjectCollection<Spacecraft, SpacecraftView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
    return project_spacecraft<true>(owner, entity);
}

template <bool ReadOnly>
static DockingHostView<ReadOnly> project_host(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    auto& previous = owner.template get<PreviousTransform>(entity);
    auto& ports = owner.template get<DockingPorts>(entity);
    return {
        owner.template get<Identity>(entity).id, {owner.template get<Location>(entity), owner},
        WorldRegistry::body<ReadOnly>(owner, entity), previous.position, previous.angle,
        owner.template get<AssemblyMass>(entity).center, ports.shield_radius, ports.ports,
        owner.template get<AssemblyMass>(entity), owner.template try_get<Health>(entity)
    };
}

template <>
template <>
DockingHostWrite ObjectCollection<DockingPorts, DockingHostView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_host<false>(owner, entity);
}

template <>
template <>
DockingHostRead ObjectCollection<DockingPorts, DockingHostView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
    return project_host<true>(owner, entity);
}

template <bool ReadOnly>
static OrbitalStationView<ReadOnly> project_orbital_station(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    auto& hull = owner.template get<Hull>(entity);
    auto& orbit = owner.template get<StationOrbit>(entity);
    return {
        project_host<ReadOnly>(owner, entity), hull.name, owner.template get<AssemblyMass>(entity).dry.mass,
        hull.width, hull.length,
        owner.template get<CollisionShape>(entity).colliders,
        {owner, orbit.parent}, orbit.target_orbit, orbit.stationkeeping_enabled, orbit.telemetry,
        owner.template get<AssemblyResources>(entity).totals.fuel, {owner, entity}
    };
}

template <>
template <>
OrbitalStationWrite ObjectCollection<OrbitalStation, OrbitalStationView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_orbital_station<false>(owner, entity);
}

template <>
template <>
OrbitalStationRead ObjectCollection<OrbitalStation, OrbitalStationView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
    return project_orbital_station<true>(owner, entity);
}

} // namespace sim
