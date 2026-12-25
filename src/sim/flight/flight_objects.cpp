#include "sim/flight/flight_objects.hpp"

namespace sim {

void instantiate(WorldRegistry& world, ecs::Entity root, const CollisionShape& shape) {
    world.emplace<CollisionShape>(root, shape);
}

void instantiate(WorldRegistry& world, ecs::Entity module, const MiningRig& rig) {
    world.emplace<MiningRig>(module, rig);
}

const MiningRig* mining_rig(const WorldRegistry& world, std::uint32_t actor) {
    const auto* modules = world.try_get<ModuleIndex<MiningRig>>(world.resolve(actor));
    if (!modules) return nullptr;
    for (auto part : modules->entities) {
        const auto* health = world.try_get<Health>(part);
        if (health && health->hit_points <= 0) continue;
        if (const auto* rig = world.try_get<MiningRig>(part)) return rig;
    }
    return nullptr;
}

void instantiate(WorldRegistry& world, ecs::Entity root, const CargoTerminal& terminal) {
    world.emplace<CargoTerminal>(root, terminal);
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
        coverage.survey_range = std::max(coverage.survey_range, sensor->survey_range);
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

void instantiate(WorldRegistry& world, ecs::Entity root, const FlightControlDefinition&) {
    world.emplace<FlightControl>(root);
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
    const auto* target_lock = owner.template try_get<TargetLock>(entity);
    static const std::optional<std::uint32_t> no_target;
    auto& docking_assist = owner.template get<FlightControl>(entity);
    auto* warp_execution = owner.template try_get<WarpExecution>(entity);
    static const WarpExecution idle{};
    return {
        identity.id, {location, owner}, WorldRegistry::body<ReadOnly>(owner, entity), previous.position,
        previous.angle,
        hull.length, hull.bounding_radius, collision_shape.colliders,
        health.hit_points, health.maximum_hit_points, health.impact_energy_per_hit_point,
        totals.fuel, totals.capacity,
        energy ? energy->warp_energy_j : empty_energy,
        target_lock ? target_lock->selected_target : no_target,
        docking_assist.docking_assist,
        {location, owner},
        {warp_execution, warp_execution ? *warp_execution : idle, location, warp_drive_settings},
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
        {0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0},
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
        project_flight<ReadOnly>(owner, entity),
        hull.name, hull.width, owner.template get<AssemblyMass>(entity).dry.mass,
        totals.cargo_capacity, totals.cargo_lots,
        ammo.standard_ammo, ammo.homing_ammo, ammo.railgun_ammo,
        weapons.standard_missile, weapons.homing_missile, weapons.railgun,
        controls.weapon_cooldown, controls.next_missile_hatch, controls.next_turret,
        controls.selected_weapon,
        radar.radar_range, radar.target_acquisition_range,
        {owner, equipment.engines}, {owner, turrets ? turrets->entities : none}, weapons,
        equipment.engine_work, equipment.assisted_throttle, control
    };
}

template <>
template <>
SpacecraftWrite ObjectCollection<FlightControl, SpacecraftView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_spacecraft<false>(owner, entity);
}

template <>
template <>
SpacecraftRead ObjectCollection<FlightControl, SpacecraftView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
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
OrbitalStationWrite ObjectCollection<StationOrbit, OrbitalStationView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_orbital_station<false>(owner, entity);
}

template <>
template <>
OrbitalStationRead ObjectCollection<StationOrbit, OrbitalStationView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
    return project_orbital_station<true>(owner, entity);
}

} // namespace sim
