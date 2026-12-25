#include "sim/models/assembly.hpp"
#include "sim/flight/flight_objects.hpp"

#include <cmath>
#include <limits>
#include <set>

namespace sim {

namespace {

bool positive(double value) {
    return std::isfinite(value) && value > 0;
}

bool finite(Vec2 value) {
    return std::isfinite(value.x) && std::isfinite(value.y);
}

bool dimensions(Vec2 size) {
    return positive(size.x) && positive(size.y);
}

const MountPoint& slot_of(const MountPoints& points, const std::string& slot) {
    for (const auto& point : points.slots) {
        if (point.name == slot) return point;
    }
    throw std::invalid_argument("unknown mounting point");
}

void check_fit(const MountPoint& slot, const ModuleDefinition& module, double mass) {
    if (slot.kind != module.kind) throw std::invalid_argument("wrong module category");
    if (slot.max_mass && mass > *slot.max_mass) throw std::invalid_argument("mount overloaded");
    if (slot.max_size && (!module.size || module.size->x > slot.max_size->x || module.size->y > slot.max_size->y)) {
        throw std::invalid_argument("module exceeds mount dimensions");
    }
    for (auto service : module.required) {
        if (std::find(slot.supplied.begin(), slot.supplied.end(), service) == slot.supplied.end()) {
            throw std::invalid_argument("missing mount connection");
        }
    }
}

} // namespace

void MassMoments::add(MassDefinition part, Vec2 offset, double angle) {
    if (!positive(part.mass) || !finite(part.center) || !std::isfinite(part.inertia) || part.inertia < 0) {
        throw std::invalid_argument("invalid mass properties");
    }
    const auto center = offset + rotated(part.center, angle);
    first += center * part.mass;
    mass += part.mass;
    inertia += part.inertia + part.mass * center.length_squared();
}

MassDefinition MassMoments::properties() const {
    if (!positive(mass)) throw std::invalid_argument("invalid assembly mass");
    const auto center = first / mass;
    const auto moment = inertia - mass * center.length_squared();
    if (!finite(center) || !std::isfinite(moment) || moment < 0) throw std::invalid_argument("invalid inertia");
    return {mass, center, moment};
}

void PrototypeCatalog::validate(ecs::Entity key) {
    auto& record = data.get<Record>(key);
    const bool controlled = data.has<Field<FlightControlDefinition>>(key);
    const auto* station = data.try_get<Field<OrbitControlDefinition>>(key);
    const auto* missile = data.try_get<Field<MissileSeries>>(key);
    const auto* projectile = data.try_get<Field<ProjectileSeries>>(key);
    const auto* mount_definition = data.try_get<Field<ModuleDefinition>>(key);
    auto* frame = data.try_get<Field<Hull>>(key);
    const auto* geometry = data.try_get<Field<CollisionShape>>(key);
    const auto* ports_definition = data.try_get<Field<DockingPorts>>(key);
    const auto roles = (frame != nullptr) + (missile != nullptr) + (projectile != nullptr);
    if (roles > 1 || (roles && mount_definition) || ((station || controlled) && !frame) || (station && controlled)
        || (ports_definition && !station && !controlled)) {
        throw std::invalid_argument("conflicting model definitions");
    }
    auto* flight = frame ? &frame->value : nullptr;
    const auto* shape = geometry ? &geometry->value : nullptr;
    const auto require_mount = [&](MountKind kind, bool present) {
        if (present != (mount_definition && mount_definition->value.kind == kind)) {
            throw std::invalid_argument("module category and function disagree");
        }
    };
    require_mount(MountKind::MiningRig, data.has<Field<MiningRig>>(key));
    if (const auto* rig = data.try_get<Field<MiningRig>>(key)) {
        if (!positive(rig->value.lots_per_second) || !positive(rig->value.reach_m))
            throw std::invalid_argument("invalid mining rig");
    }
    require_mount(MountKind::Tank, data.has<Field<FuelDefinition>>(key));
    require_mount(MountKind::Cargo, data.has<Field<CargoDefinition>>(key));
    require_mount(MountKind::Engine, data.has<Field<EngineSpecification>>(key));
    require_mount(MountKind::Turret, data.has<Field<TurretSpecification>>(key));
    require_mount(MountKind::WarpDrive, data.has<Field<WarpDefinition>>(key));
    require_mount(MountKind::Launcher, data.has<Field<LauncherDefinition>>(key));
    if (mount_definition && mount_definition->value.kind == MountKind::Sensor && !data.has<Field<Sensors>>(key)) {
        throw std::invalid_argument("sensor module missing sensors");
    }
    if (const auto* launcher = data.try_get<Field<LauncherDefinition>>(key)) {
        if (!finite(launcher->value.exit_offset) || !travel::valid_quantity(launcher->value.reload_time)) {
            throw std::invalid_argument("invalid launcher");
        }
    }
    if (flight && (!positive(flight->length) || !positive(flight->width) || !positive(flight->bounding_radius)
        || (controlled && !data.has<Field<HealthDefinition>>(key)))) throw std::invalid_argument("invalid spacecraft model");
    if (shape) {
        for (const auto& circle : shape->colliders) {
            const double extent = circle.local_center.length() + circle.radius;
            if (!positive(circle.radius) || !positive(extent)) throw std::invalid_argument("invalid collider extent");
            if (flight) flight->bounding_radius = std::max(flight->bounding_radius, extent);
        }
    }
    if (station && (!travel::valid_quantity(station->value.shield_radius)
        || !travel::valid_quantity(station->value.maximum_acceleration)
        || !travel::valid_quantity(station->value.maximum_angular_acceleration)
        || !positive(station->value.specific_impulse))) {
        throw std::invalid_argument("invalid orbit control definition");
    }
    if (const auto* terminal = data.try_get<Field<CargoTerminal>>(key)) {
        if (!positive(terminal->value.range_m) || terminal->value.range_m > 1500)
            throw std::invalid_argument("invalid cargo terminal range");
    }
    if (ports_definition) {
        const auto& layout = ports_definition->value;
        std::set<std::size_t> ports;
        for (const auto& port : layout.ports) {
            if (!ports.insert(port.id).second) throw std::invalid_argument("duplicate port ID");
            if (port.occupied_ship || !finite(port.local_position) || !finite(port.outward_normal)
                || !positive(port.outward_normal.length_squared()) || !positive(port.maximum_ship_length)
                || !positive(port.corridor_length) || !positive(port.corridor_half_width)) {
                throw std::invalid_argument("invalid port geometry");
            }
        }
    }
    if (missile) {
        const auto& spec = missile->value.specification;
        const double exhaust = spec.specific_impulse * constants::standard_gravity;
        if (!positive(spec.dry_mass()) || !positive(spec.wet_mass) || !positive(exhaust)
            || !positive(spec.maximum_thrust / exhaust) || !positive(spec.maximum_thrust / spec.dry_mass())
            || !positive(0.5 * spec.wet_mass * spec.collision_radius * spec.collision_radius) || !travel::valid_quantity(spec.fuel_mass)
            || !positive(spec.collision_radius) || !positive(spec.maximum_thrust)
            || !positive(spec.specific_impulse) || !positive(spec.lifetime)
            || !travel::valid_quantity(spec.seeker_range) || !travel::valid_quantity(spec.turn_rate)) {
            throw std::invalid_argument("invalid missile model");
        }
    }
    if (projectile) {
        const auto& spec = projectile->value;
        if (!positive(spec.mass) || !positive(spec.radius) || !positive(spec.lifetime)) {
            throw std::invalid_argument("invalid projectile model");
        }
    }
    if (const auto* drive = data.try_get<Field<WarpDefinition>>(key)) {
        const auto& timing = drive->value.settings;
        const auto valid_time = [](double duration) { return duration == 0 || travel::duration_ticks(duration).has_value(); };
        if (!(timing.storm_protection >= 0 && timing.storm_protection <= 1)
            || !travel::valid_quantity(drive->value.energy.warp_energy_j) || !valid_time(timing.opening_duration)
            || !valid_time(timing.exit_duration) || !valid_time(timing.cooldown_duration)
            || !valid_time(timing.nominal_preparation) || !valid_time(timing.nominal_transit)) {
            throw std::invalid_argument("invalid warp model");
        }
    }
    if (const auto* sensors = data.try_get<Field<Sensors>>(key)) {
        if (!travel::valid_quantity(sensors->value.survey_range) || !travel::valid_quantity(sensors->value.radar_range)
            || !travel::valid_quantity(sensors->value.target_acquisition_range)) throw std::invalid_argument("invalid sensors");
    }
    const auto* points = data.try_get<Field<MountPoints>>(key);
    if (points) {
        const auto& layout = points->value;
        for (const auto& slot : layout.slots) {
            if (slot.name.empty() || &slot_of(layout, slot.name) != &slot || !finite(slot.position)
                || !std::isfinite(slot.angle) || (slot.max_mass && !positive(*slot.max_mass))
                || (slot.max_size && !dimensions(*slot.max_size))) {
                throw std::invalid_argument("invalid or duplicate slot");
            }
        }
    }
    if (const auto* module = data.try_get<Field<ModuleDefinition>>(key)) {
        if (module->value.size && !dimensions(*module->value.size)) throw std::invalid_argument("invalid module dimensions");
    }
    if (const auto* engine = data.try_get<Field<EngineSpecification>>(key)) {
        const auto& spec = *engine->value;
        if (!std::isfinite(spec.maximum_thrust) || spec.maximum_thrust < 0
            || !std::isfinite(spec.specific_impulse) || spec.specific_impulse < 0
            || (spec.maximum_thrust > 0 && (!positive(spec.specific_impulse * constants::standard_gravity)
                || !positive(spec.maximum_thrust / (spec.specific_impulse * constants::standard_gravity))))
            || !std::isfinite(spec.maximum_gimbal) || spec.maximum_gimbal < 0
            || !std::isfinite(spec.reverse_thrust_factor) || spec.reverse_thrust_factor < 0
            || spec.reverse_thrust_factor > 1) {
            throw std::invalid_argument("invalid propulsion");
        }
    }
    if (const auto* turret = data.try_get<Field<TurretSpecification>>(key)) {
        if (!travel::valid_quantity(turret->value->maximum_turn_rate)
            || !travel::valid_quantity(turret->value->muzzle_offset)) {
            throw std::invalid_argument("invalid turret");
        }
    }
    if (const auto* health = data.try_get<Field<HealthDefinition>>(key)) {
        if (!positive(health->value.maximum) || !positive(health->value.impact_energy_per_point)) {
            throw std::invalid_argument("invalid health");
        }
    }

    MassMoments moments;
    MassMoments full;
    const auto* dry = data.try_get<Field<MassDefinition>>(key);
    if (dry) {
        moments.add(dry->value);
        full.add(dry->value);
    }
    auto known_mass = dry != nullptr || (mount_definition && mount_definition->value.kind == MountKind::Structural
        && !record.installations.empty());
    std::size_t drive_count = data.has<Field<WarpDefinition>>(key);
    std::size_t launcher_count = data.has<Field<LauncherDefinition>>(key);
    auto turret_count = static_cast<std::size_t>(data.has<Field<TurretSpecification>>(key));
    if (const auto* fuel = data.try_get<Field<FuelDefinition>>(key)) {
        if (!positive(fuel->value.capacity)) throw std::invalid_argument("invalid fuel capacity");
        full.add({fuel->value.capacity, {}, 0});
    }
    if (const auto* cargo = data.try_get<Field<CargoDefinition>>(key)) {
        if (!cargo->value.lots || !std::isfinite(cargo->value.mass_per_lot) || cargo->value.mass_per_lot < 0) {
            throw std::invalid_argument("invalid cargo");
        }
        if (cargo->value.mass_per_lot > 0) {
            full.add({static_cast<double>(cargo->value.lots) * cargo->value.mass_per_lot, {}, 0});
        }
    }
    for (const auto& installation : record.installations) {
        const auto* module = try_get<ModuleDefinition>(installation.model);
        if (!points || !module) throw std::invalid_argument("missing attachment interface");
        const auto& slot = slot_of(points->value, installation.slot);
        const auto& child = model(installation.model);
        if (slot.max_mass && !child.known_loaded_mass) throw std::invalid_argument("mount mass is unknown");
        check_fit(slot, *module, child.loaded.mass);
        known_mass = known_mass && child.known_loaded_mass;
        turret_count += child.turret_count;
        drive_count += child.drive_count;
        launcher_count += child.launcher_count;
        if (drive_count > 1) throw std::invalid_argument("multiple warp drives require a coordination policy");
        if (child.dry.mass) moments.add(child.dry, slot.position, slot.angle);
        if (child.loaded.mass) full.add(child.loaded, slot.position, slot.angle);
    }
    if (!mount_definition && !controlled && !station && (drive_count || launcher_count || turret_count)) {
        throw std::invalid_argument("passive body cannot operate flight equipment");
    }
    if (auto* armament = data.try_get<Field<ArmamentDefinition>>(key)) {
        auto& setup = armament->value;
        auto& weapons = setup.weapons;
        const auto& ammo = setup.ammunition;
        const auto& controls = setup.controls;
        if ((!controlled && !station) || !data.has<Field<HealthDefinition>>(key) || ammo.standard_ammo < 0 || ammo.homing_ammo < 0 || ammo.railgun_ammo < 0
            || controls.next_missile_hatch < 0 || (launcher_count ? static_cast<std::size_t>(controls.next_missile_hatch) >= launcher_count
                : controls.next_missile_hatch != 0 || ammo.standard_ammo || ammo.homing_ammo)
            || (turret_count ? controls.next_turret >= turret_count : controls.next_turret != 0)
            || controls.weapon_cooldown != 0) {
            throw std::invalid_argument("invalid armament inventory");
        }
        const auto validate_missile = [&](const std::optional<PrototypeId>& id, int count,
                                          MissileType kind, MissileSpecification& value) {
            if (!id) {
                if (count) throw std::invalid_argument("missiles require a published series");
                return;
            }
            const auto* series = try_get<MissileSeries>(*id);
            if (!series || series->type != kind) throw std::invalid_argument("wrong missile series");
            value = series->specification;
            if (count) full.add({count * value.wet_mass, {}, 0});
        };
        validate_missile(weapons.standard_series, ammo.standard_ammo, MissileType::Standard, weapons.standard_missile);
        validate_missile(weapons.homing_series, ammo.homing_ammo, MissileType::Homing, weapons.homing_missile);
        if (weapons.railgun_series) {
            const auto* series = try_get<ProjectileSeries>(*weapons.railgun_series);
            if (!series || !positive(weapons.railgun.muzzle_velocity)
                || !travel::valid_quantity(weapons.railgun.reload_time)
                || !positive(series->mass * weapons.railgun.muzzle_velocity)
                || !positive(weapons.railgun.muzzle_velocity * weapons.railgun.muzzle_velocity)) {
                throw std::invalid_argument("invalid railgun model");
            }
            weapons.railgun.projectile_mass = series->mass;
            weapons.railgun.projectile_radius = series->radius;
            weapons.railgun.projectile_lifetime = series->lifetime;
            if (ammo.railgun_ammo) full.add({ammo.railgun_ammo * series->mass, {}, 0});
        } else if (ammo.railgun_ammo) {
            throw std::invalid_argument("projectiles require a published series");
        }
    }
    const bool module = mount_definition != nullptr;
    record.dry = module && moments.mass == 0 ? MassDefinition{} : moments.properties();
    record.loaded = module && full.mass == 0 ? MassDefinition{} : full.properties();
    record.known_loaded_mass = known_mass;
    record.turret_count = turret_count;
    record.drive_count = drive_count;
    record.launcher_count = launcher_count;
    if (record.dry.inertia == 0 && !module) {
        throw std::invalid_argument("zero root inertia");
    }
    if (missile && (record.dry.mass != missile->value.specification.dry_mass()
        || record.loaded.mass != missile->value.specification.wet_mass)) {
        throw std::invalid_argument("missile mass differs from series");
    }
    if (projectile && (record.dry.mass != projectile->value.mass || record.loaded.mass != record.dry.mass)) {
        throw std::invalid_argument("projectile mass differs from series");
    }
}

void instantiate(WorldRegistry& world, ecs::Entity entity, const std::shared_ptr<const EngineSpecification>& engine) {
    world.emplace<ModuleSpecification<EngineSpecification>>(entity, engine);
    world.emplace<EngineThrust>(entity);
}

void instantiate(WorldRegistry& world, ecs::Entity entity, const std::shared_ptr<const TurretSpecification>& turret) {
    world.emplace<ModuleSpecification<TurretSpecification>>(entity, turret);
    world.emplace<TurretAim>(entity);
    world.emplace<TurretCycle>(entity);
}

void instantiate(WorldRegistry& world, ecs::Entity entity, const FuelDefinition& fuel) {
    world.emplace<FuelTank>(entity, FuelTank{fuel.capacity, fuel.capacity});
}

void instantiate(WorldRegistry& world, ecs::Entity entity, const CargoDefinition& cargo) {
    world.emplace<CargoHold>(entity, CargoHold{cargo.lots, 0, cargo.mass_per_lot});
}

void instantiate(WorldRegistry& world, ecs::Entity entity, const HealthDefinition& health) {
    world.emplace<Health>(entity, Health{health.maximum, health.maximum, health.impact_energy_per_point});
}

void PrototypeCatalog::populate(WorldRegistry& world, ecs::Entity object, PrototypeId id) const {
    const auto& record = model(id);
    world.emplace<PrototypeRef>(object, PrototypeRef{id});
    for (const auto& op : record.operations) {
        if (op.spawn) op.spawn(data, id.key, world, object);
    }
    if (record.installations.empty()) return;
    const auto& points = data.get<Field<MountPoints>>(id.key).value;
    auto& children = world.emplace<MountedModules>(object).children;
    children.reserve(record.installations.size());
    for (const auto& mount : record.installations) {
        const auto& slot = slot_of(points, mount.slot);
        const auto child = world.create_module();
        // После reserve добавление handle не бросает. Корень владеет даже неполным модулем.
        children.push_back(child);
        world.emplace<Location>(child, Location{Contained{object}});
        world.emplace<Attachment>(child, Attachment{slot.position, slot.angle});
        populate(world, child, mount.model);
    }
}

template <class T>
static void index_source(WorldRegistry& world, ecs::Entity root, ecs::Entity object) {
    if (!world.try_get<T>(object)) return;
    auto* index = world.try_get<ModuleIndex<T>>(root);
    if (!index) index = &world.emplace<ModuleIndex<T>>(root);
    index->entities.push_back(object);
}

static void index_modules(WorldRegistry& world, ecs::Entity root, ecs::Entity object, Vec2 position, double angle,
    AssemblyResources& resources, Propulsion& equipment) {
    if (root != object) {
        index_source<Sensors>(world, root, object);
        index_source<MiningRig>(world, root, object);
        index_source<MissileLauncher>(world, root, object);
        index_source<WarpDriveSettings>(world, root, object);
    }
    if (world.try_get<FuelTank>(object)) resources.tanks.push_back({object, position});
    if (world.try_get<CargoHold>(object)) resources.holds.push_back({object, position});
    if (world.try_get<ModuleSpecification<EngineSpecification>>(object)) equipment.engines.push_back(object);
    if (world.try_get<ModuleSpecification<TurretSpecification>>(object)) {
        index_source<TurretAim>(world, root, object);
        auto& aim = world.get<TurretAim>(object);
        aim.local_angle += angle;
        aim.desired_local_angle += angle;
    }
    if (const auto* modules = world.try_get<MountedModules>(object)) {
        for (auto child : modules->children) {
            const auto& attachment = world.get<Attachment>(child);
            const auto point = position + rotated(attachment.local_position, angle);
            const auto direction = angle + attachment.local_angle;
            world.emplace<AssemblyAttachment>(child, AssemblyAttachment{point, direction});
            index_modules(world, root, child, point, direction, resources, equipment);
        }
    }
}

ecs::Entity PrototypeCatalog::spawn(WorldRegistry& world, PrototypeId id, std::uint32_t identity,
    std::uint32_t system, Vec2 position) const {
    WorldRegistry::Insertion transaction(world);
    const auto root = place(world, ModelPlacement{id, identity, system, position, {}, 0, 0, {}, {}});
    transaction.commit();
    return root;
}

ecs::Entity PrototypeCatalog::place(WorldRegistry& world, const ModelPlacement& placement) const {
    if (!placement.system || !finite(placement.position) || !finite(placement.velocity)
        || !std::isfinite(placement.angle) || !std::isfinite(placement.angular_velocity)) {
        throw std::invalid_argument("invalid placement");
    }
    const auto& record = model(placement.model);
    if (!positive(record.dry.inertia)) throw std::invalid_argument("invalid root inertia");
    if (try_get<ModuleDefinition>(placement.model)) {
        throw std::invalid_argument("world: equipment requires an attachment");
    }
    const auto root = world.create(placement.id);
    world.emplace<Location>(root, Location{InSystem{placement.system}});
    RigidBody2D body;
    world.add_body(root, body, placement.position);
    world.emplace<AssemblyMass>(root, AssemblyMass{{}, record.dry});
    populate(world, root, placement.model);
    if (placement.name) {
        auto* hull = world.try_get<Hull>(root);
        if (!hull) throw std::invalid_argument("world: name requires a hull");
        hull->name = *placement.name;
    }
    if (placement.hit_points) {
        auto* health = world.try_get<Health>(root);
        if (!health || !travel::valid_quantity(*placement.hit_points) || *placement.hit_points > health->maximum_hit_points) {
            throw std::invalid_argument("world: invalid starting health");
        }
        health->hit_points = *placement.hit_points;
    }
    if (world.try_get<Hull>(root)) {
        if (!world.try_get<CollisionShape>(root)) world.emplace<CollisionShape>(root);
        if (const auto* control = try_get<OrbitControlDefinition>(placement.model)) {
            auto* host = world.try_get<DockingPorts>(root);
            if (!host) host = &world.emplace<DockingPorts>(root);
            host->shield_radius = control->shield_radius;
        }
    }
    const bool controlled = world.try_get<FlightControl>(root);
    if (!controlled && !world.try_get<StationOrbit>(root) && !world.try_get<MissileShape>(root)
        && !world.try_get<ProjectileShape>(root)) {
        world.emplace<BallisticMotion>(root);
    }
    auto& resources = world.emplace<AssemblyResources>(root);
    auto& equipment = world.emplace<Propulsion>(root);
    index_modules(world, root, root, {}, 0, resources, equipment);
    if (world.try_get<Sensors>(root) || world.try_get<ModuleIndex<Sensors>>(root)) {
        world.emplace<SensorCoverage>(root);
        refresh_sensors(world, root);
    }
    if (world.try_get<WeaponsControl>(root) || world.try_get<SensorCoverage>(root)) {
        world.emplace<TargetLock>(root);
    }
    if (controlled && world.try_get<ModuleIndex<WarpDriveSettings>>(root)) world.emplace<WarpExecution>(root);
    if (!resources.holds.empty()) world.emplace<CargoManifest>(root);
    refresh_assembly(world, root);
    if (placement.fuel) {
        const auto capacity = world.get<AssemblyResources>(root).totals.capacity;
        if (!std::isfinite(*placement.fuel) || *placement.fuel < 0 || *placement.fuel > capacity) {
            throw std::invalid_argument("invalid starting fuel");
        }
        set_assembly_fuel(world, root, *placement.fuel);
    }
    auto& motion = world.get<Kinematics>(root);
    motion = {placement.position, placement.velocity, placement.angle, placement.angular_velocity};
    world.get<PreviousTransform>(root) = {placement.position, placement.angle};
    return root;
}

namespace {

double fuel_after_change(const FuelTank& tank, double fraction, bool filling) {
    if (filling) return tank.fuel_mass + (tank.maximum_fuel_mass - tank.fuel_mass) * fraction;
    return tank.fuel_mass * fraction;
}

} // namespace

static void update_assembly(WorldRegistry& world, ecs::Entity root, double fraction, bool filling,
    std::optional<std::uint64_t> cargo_lots = {}, std::optional<double> target_fuel = {}) {
    auto& state = world.get<AssemblyMass>(root);
    auto& resources = world.get<AssemblyResources>(root);
    ResourceTotals updated{};
    MassMoments moments;
    moments.add(state.dry);
    for (const auto& module : resources.tanks) {
        const auto& tank = world.get<FuelTank>(module.entity);
        if (!std::isfinite(tank.fuel_mass) || tank.fuel_mass < 0 || tank.fuel_mass > tank.maximum_fuel_mass) {
            throw std::invalid_argument("invalid tank fill");
        }
        updated.capacity += tank.maximum_fuel_mass;
        const auto fuel = target_fuel && resources.tanks.size() == 1
            ? *target_fuel : fuel_after_change(tank, fraction, filling);
        updated.fuel += fuel;
        if (fuel != 0) moments.add({fuel, module.position, 0});
    }
    auto remaining = cargo_lots.value_or(0);
    for (const auto& module : resources.holds) {
        const auto& hold = world.get<CargoHold>(module.entity);
        const auto lots = cargo_lots ? std::min(remaining, hold.cargo_capacity_lots) : hold.cargo_lots;
        if (lots > hold.cargo_capacity_lots
            || hold.cargo_capacity_lots > std::numeric_limits<std::uint64_t>::max() - updated.cargo_capacity) {
            throw std::invalid_argument("cargo overload");
        }
        updated.cargo_lots += lots;
        updated.cargo_capacity += hold.cargo_capacity_lots;
        if (cargo_lots) remaining -= lots;
        const auto mass = static_cast<double>(lots) * hold.mass_per_lot;
        if (mass != 0) moments.add({mass, module.position, 0});
    }
    if (remaining) throw std::invalid_argument("cargo overload");
    if (const auto* ammo = world.try_get<Ammunition>(root)) {
        const auto& weapons = world.get<WeaponLoadout>(root);
        const auto mass = ammo->standard_ammo * weapons.standard_missile.wet_mass
            + ammo->homing_ammo * weapons.homing_missile.wet_mass
            + ammo->railgun_ammo * weapons.railgun.projectile_mass;
        if (mass != 0) moments.add({mass, {}, 0});
    }
    const auto unloaded = moments.properties();
    auto* ports = world.try_get<DockingPorts>(root);
    if (ports && ports->docked_mass.mass > 0) moments.add(ports->docked_mass.properties());
    const auto result = moments.properties();
    if (!positive(result.inertia)) throw std::invalid_argument("zero assembly inertia");
    auto& body = world.get<RigidBody>(root);
    // Изменяем запасы только после успешной проверки будущей конфигурации.
    if ((filling && fraction != 0) || (!filling && fraction != 1)) {
        for (const auto& module : resources.tanks) {
            auto& tank = world.get<FuelTank>(module.entity);
            tank.fuel_mass = target_fuel && resources.tanks.size() == 1
                ? *target_fuel : fuel_after_change(tank, fraction, filling);
        }
    }
    if (cargo_lots) {
        remaining = *cargo_lots;
        for (const auto& module : resources.holds) {
            auto& hold = world.get<CargoHold>(module.entity);
            hold.cargo_lots = std::min(remaining, hold.cargo_capacity_lots);
            remaining -= hold.cargo_lots;
        }
    }
    const auto change = result.center - state.center;
    if (change.x != 0 || change.y != 0) {
        auto& motion = world.get<Kinematics>(root);
        const auto shift = rotated(change, motion.angle);
        motion.position += shift;
        motion.velocity += perpendicular(shift) * motion.angular_velocity;
        auto& previous = world.get<PreviousTransform>(root);
        previous.position += rotated(change, previous.angle);
    }
    body.mass = result.mass;
    body.inertia = result.inertia;
    state.center = result.center;
    state.center_radius = result.center.length();
    state.unloaded = unloaded;
    resources.totals = updated;
}

void refresh_assembly(WorldRegistry& world, ecs::Entity root) {
    update_assembly(world, root, 1, false);
}

double consume_fuel(WorldRegistry& world, ecs::Entity root, double requested) {
    if (!std::isfinite(requested) || requested < 0) throw std::invalid_argument("invalid fuel request");
    const auto total = world.get<AssemblyResources>(root).totals.fuel;
    if (total == 0 || requested == 0) return 0;
    const auto consumed = std::min(requested, total);
    update_assembly(world, root, (total - consumed) / total, false);
    return consumed;
}

void set_assembly_fuel(WorldRegistry& world, ecs::Entity root, double quantity) {
    const auto& state = world.get<AssemblyResources>(root).totals;
    if (!std::isfinite(quantity) || quantity < 0 || quantity > state.capacity) {
        throw std::invalid_argument("invalid fuel quantity");
    }
    if (quantity == state.fuel) return;
    if (quantity < state.fuel) update_assembly(world, root, quantity / state.fuel, false, {}, quantity);
    else update_assembly(world, root, (quantity - state.fuel) / (state.capacity - state.fuel), true, {}, quantity);
}

bool set_assembly_cargo(WorldRegistry& world, ecs::Entity root, std::uint64_t lots) {
    const auto& state = world.get<AssemblyResources>(root).totals;
    if (lots > state.cargo_capacity) return false;
    if (lots != state.cargo_lots) update_assembly(world, root, 1, false, lots);
    return true;
}

} // namespace sim
