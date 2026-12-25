#include "model_fixture.hpp"
#include "sim/models/assembly.hpp"
#include "sim/flight/flight_objects.hpp"
#include "sim/simulation.hpp"
#include "sim/agents/agent_simulation.hpp"
#include "graph_test_support.hpp"

#include <cmath>
#include <source_location>

namespace {

using namespace sim;
using graph_tests::expect;
using graph_tests::expect_throws;

void near(double value, double expected, std::source_location where = std::source_location::current()) {
    expect(std::abs(value - expected) < 1e-8, ("mass property mismatch at " + std::to_string(where.line())).c_str());
}

PrototypeId make_tank(PrototypeCatalog& catalog, double capacity) {
    auto tank = catalog.create("tank");
    tank.emplace<MassDefinition>(100.0, Vec2{}, 50.0);
    tank.emplace<ModuleDefinition>(MountKind::Tank, Vec2{2, 1}, std::vector{Connection::Fuel});
    tank.emplace<FuelDefinition>(capacity);
    return catalog.publish(std::move(tank));
}

MountPoint tank_slot(std::string name, double y) {
    return {std::move(name), MountKind::Tank, {0, y}, 0, 3100.0, Vec2{2, 1}, {Connection::Fuel}};
}

void mounting_rules() {
    PrototypeCatalog catalog;
    const auto tank = make_tank(catalog, 3000);
    auto draft = catalog.create("carrier");
    draft.emplace<MountPoints>(std::vector{tank_slot("port", 1)});
    draft.mount("port", tank);
    expect_throws<std::invalid_argument>([&] { draft.mount("port", tank); }, "duplicate mount");
    const auto reject = [&](MountPoint point) {
        draft.replace<MountPoints>(std::vector{point});
        expect_throws<std::invalid_argument>([&] { catalog.publish(std::move(draft)); }, "unsafe assembly published");
    };
    auto slot = tank_slot("port", 1);
    slot.max_mass = 3099;
    reject(slot);
    slot = tank_slot("port", 1);
    slot.kind = MountKind::Turret;
    reject(slot);
    slot = tank_slot("port", 1);
    slot.max_size = Vec2{1.9, 1};
    reject(slot);
    slot = tank_slot("port", 1);
    slot.supplied = {Connection::Data};
    reject(slot);
    reject(tank_slot("removed", 1));
    expect(catalog.matching<MountPoints>().empty(), "draft leaked into catalog");
    draft.replace<MountPoints>(std::vector{tank_slot("port", 1)});
    auto id = catalog.publish(std::move(draft));
    near(catalog.loaded_mass(id), 3100);
    expect_throws<std::logic_error>([&] { draft.remove<MountPoints>(); }, "published model changed");
    PrototypeCatalog other;
    expect_throws<std::invalid_argument>([&] { other.clone(id, "foreign"); }, "foreign model");
}

void composition() {
    PrototypeCatalog catalog;
    auto left = make_tank(catalog, 3000);
    auto right = make_tank(catalog, 1000);

    auto hold = catalog.create("hold");
    hold.emplace<ModuleDefinition>(MountKind::Cargo, Vec2{1, 1}, std::vector<Connection>{});
    hold.emplace<MassDefinition>(100.0, Vec2{}, 10.0);
    hold.emplace<CargoDefinition>(10U, 25.0);
    auto cargo = catalog.publish(std::move(hold));

    auto set = catalog.create("supply");
    set.mount("left", left);
    set.mount("right", right);
    set.mount("hold", cargo);
    set.emplace<MassDefinition>(700.0, Vec2{}, 1000.0);
    set.emplace<HealthDefinition>(500.0, 100.0);
    auto supply = catalog.publish_set(std::move(set));

    auto builder = catalog.create("ship");
    builder.emplace<HealthDefinition>(200.0, 50.0);
    expect_throws<std::invalid_argument>([&] { builder.apply(supply); }, "set conflict");
    builder.remove<HealthDefinition>();
    builder.apply(supply);
    builder.emplace<MountPoints>(std::vector{
        tank_slot("left", 2), tank_slot("right", -2),
        MountPoint{"hold", MountKind::Cargo, {3, 0}, 0, 350, {}, {}}
    });
    auto ship = catalog.publish(std::move(builder));
    auto modified = catalog.clone(ship, "heavy");
    modified.replace<HealthDefinition>(900.0, 100.0);
    const auto heavy = catalog.publish(std::move(modified));
    expect(catalog.matching<HealthDefinition>().size() == 2, "wrong published selection");
    near(catalog.dry_mass(ship).mass, 1000);
    near(catalog.loaded_mass(ship), 5250);

    WorldRegistry world;
    auto first = catalog.spawn(world, ship, 1, 10, {});
    auto second = catalog.spawn(world, heavy, 2, 10, {});
    near(world.get<Health>(first).hit_points, 500);
    near(world.get<Health>(second).hit_points, 900);
    auto modules = world.get<MountedModules>(first).children;
    expect(modules.size() == 3, "missing equipment");
    expect(std::get<Contained>(world.get<Location>(modules[0]).value).parent == first, "wrong parent");
    near(world.get<RigidBody>(first).mass, 5000);
    near(world.get<AssemblyMass>(first).center.y, 0.8);
    near(world.get<RigidBody>(first).inertia, 1000 + 110 + 800 + 900 + 16000 - 5000 * (0.8 * 0.8 + 0.06 * 0.06));
    near(consume_fuel(world, first, 400), 400);
    near(world.get<FuelTank>(modules[0]).fuel_mass, 2700);
    near(world.get<FuelTank>(modules[1]).fuel_mass, 900);
    near(world.get<AssemblyResources>(second).totals.fuel, 4000);
    world.get<CargoHold>(modules[2]).cargo_lots = 4;
    refresh_assembly(world, first);
    near(world.get<RigidBody>(first).mass, 4700);
    near(world.get<AssemblyMass>(first).center.x, 600.0 / 4700);
    world.get<CargoHold>(modules[2]).cargo_lots = 11;
    expect_throws<std::invalid_argument>([&] { consume_fuel(world, first, 100); }, "cargo overload");
    near(world.get<FuelTank>(modules[0]).fuel_mass, 2700);
    world.get<CargoHold>(modules[2]).cargo_lots = 4;
    near(consume_fuel(world, first, 5000), 3600);
    near(consume_fuel(world, first, 10), 0);
    WorldRegistry copy(world);
    world.destroy(first);
    for (auto part : modules) {
        expect(!world.try_get<PrototypeRef>(part) && copy.try_get<PrototypeRef>(part), "module lifetime");
    }
}

void propulsion() {
    PrototypeCatalog catalog;
    auto engine = catalog.create("engine");
    engine.emplace<ModuleDefinition>(MountKind::Engine, Vec2{1, 1}, std::vector<Connection>{});
    engine.emplace<MassDefinition>(1000.0, Vec2{}, 50.0);
    engine.emplace<EngineSpecification>(EngineSpecification{"main", EngineRole::Main, 50000, 450, 0, false, 0});
    auto motor = catalog.publish(std::move(engine));
    auto ship = catalog.create("asymmetric");
    ship.emplace<MassDefinition>(18000.0, Vec2{0, 2.0 / 3}, 10000.0);
    ship.emplace<MountPoints>(std::vector{
        MountPoint{"a", MountKind::Engine, {-8, 3}, 0, {}, {}, {}},
        MountPoint{"b", MountKind::Engine, {-8, -3}, 0, {}, {}, {}}
    });
    ship.mount("a", motor);
    ship.mount("b", motor);
    WorldRegistry world;
    auto root = catalog.spawn(world, catalog.publish(std::move(ship)), 1, 2, {});
    const auto& mass = world.get<AssemblyMass>(root);
    near(mass.center.y, 0.6);
    auto body = WorldRegistry::body<false>(world, root);
    for (auto child : world.get<MountedModules>(root).children) {
        const auto& definition = world.get<ModuleSpecification<EngineSpecification>>(child).definition;
        expect(definition.get() == catalog.try_get<EngineSpecification>(motor), "both engines share the catalog definition");
        const auto thrust = definition->maximum_thrust;
        const auto offset = world.get<Attachment>(child).local_position;
        body.apply_force_at_point({thrust, 0}, mass.world_point(world.get<Kinematics>(root), offset));
    }
    near(body.accumulated_torque, 60000);
}

void nested_mass() {
    PrototypeCatalog catalog;
    auto tank = make_tank(catalog, 1000);
    auto beam = catalog.create("beam");
    beam.emplace<ModuleDefinition>(MountKind::Structural, Vec2{5, 5}, std::vector<Connection>{});
    beam.emplace<MountPoints>(std::vector{tank_slot("inner", 2)});
    beam.mount("inner", tank);
    auto section = catalog.publish(std::move(beam));
    auto station = catalog.create("station");
    MountPoint port{"beam", MountKind::Structural, {3, 0}, std::acos(-1.0) / 2, 1099, {}, {}};
    station.emplace<MountPoints>(std::vector{port});
    station.mount("beam", section);
    expect_throws<std::invalid_argument>([&] { catalog.publish(std::move(station)); }, "nested overload");
    port.max_mass.reset();
    station.replace<MountPoints>(std::vector{port});
    const auto model = catalog.publish(std::move(station));
    WorldRegistry world;
    auto root = catalog.spawn(world, model, 1, 2, {});
    near(world.get<AssemblyMass>(root).center.x, 1);
    near(world.get<RigidBody>(root).mass, 1100);
    near(world.get<RigidBody>(root).inertia, 50);
    near(consume_fuel(world, root, 1000), 1000);
    near(world.get<RigidBody>(root).mass, 100);
    near(world.get<AssemblyMass>(root).center.x, 1);
}

struct Failure {
    ecs::Entity* created;
};

void instantiate(WorldRegistry&, ecs::Entity object, const Failure& fault) {
    *fault.created = object;
    throw std::bad_alloc{};
}

void rollback() {
    PrototypeCatalog catalog;
    ecs::Entity child{};
    auto broken = catalog.clone(make_tank(catalog, 1000), "broken");
    broken.emplace<Failure>(&child);
    auto model = catalog.publish(std::move(broken));
    auto carrier = catalog.create("carrier");
    carrier.emplace<MountPoints>(std::vector{tank_slot("port", 0)});
    carrier.mount("port", model);
    auto id = catalog.publish(std::move(carrier));
    WorldRegistry world;
    expect_throws<std::bad_alloc>([&] { catalog.spawn(world, id, 42, 1, {}); }, "expected construction failure");
    expect(world.resolve(42) == ecs::null_entity && child != ecs::null_entity
        && !world.try_get<PrototypeRef>(child), "partial assembly survived");
    world.create(42);
}

WorldDefinition model_scene() {
    WorldDefinition scene;
    StarSystem system;
    system.id = 2;
    CelestialBody star;
    star.id = 3;
    star.type = CelestialBodyType::Star;
    star.mass = 1;
    star.radius = 1;
    system.celestial_bodies.push_back(star);
    Galaxy galaxy;
    galaxy.id = 1;
    galaxy.star_systems.push_back(std::move(system));
    scene.universe.galaxies.push_back(std::move(galaxy));
    scene.active_ship = 11;
    return scene;
}

void composition_contracts() {
    PrototypeCatalog catalog;
    auto broken = catalog.create("broken");
    broken.emplace<Hull>(Hull{"broken", -1, 1, 1});
    const auto existing = make_tank(catalog, 80);
    expect_throws<std::invalid_argument>([&] {
        publish_armed(catalog, std::move(broken), {1, 0, 0}, MissileSpecification{}, {}, {});
    }, "invalid root");
    expect(catalog.matching<>().size() == 1 && catalog.try_get<FuelDefinition>(existing), "child publication leaked");
    expect_throws<std::invalid_argument>([&] {
        publish_armed(catalog, std::move(broken), {1, 0, 0}, MissileSpecification{}, {}, {});
    }, "failed root must remain editable");
    expect(catalog.matching<>().size() == 1, "retry leaked missile models");
    auto fake = catalog.create("fake tank");
    fake.emplace<ModuleDefinition>(ModuleDefinition{MountKind::Tank, {}, {}});
    fake.emplace<EngineSpecification>(EngineSpecification{"wrong", EngineRole::Main, 1000, 400, 0, false, 0});
    expect_throws<std::invalid_argument>([&] { catalog.publish(std::move(fake)); }, "wrong function accepted");

    auto radar = catalog.create("radar");
    radar.emplace<ModuleDefinition>(ModuleDefinition{MountKind::Sensor, {}, {}});
    radar.emplace<Sensors>(1000.0, 200.0);
    const auto unit = catalog.publish(std::move(radar));
    auto platform = catalog.create("platform");
    platform.emplace<ModuleDefinition>(ModuleDefinition{MountKind::Structural, {}, {}});
    platform.emplace<MountPoints>(std::vector{MountPoint{"sensor", MountKind::Sensor, {}, 0, {}, {}, {}}});
    platform.mount("sensor", unit);
    auto buoy = catalog.create("buoy");
    buoy.emplace<MassDefinition>(10.0, Vec2{}, 30.0);
    buoy.emplace<Sensors>(50.0, 20.0);
    buoy.emplace<MountPoints>(std::vector{MountPoint{"platform", MountKind::Structural, {}, 0, {}, {}, {}}});
    buoy.mount("platform", catalog.publish(std::move(platform)));
    WorldRegistry world;
    const auto root = catalog.spawn(world, catalog.publish(std::move(buoy)), 1, 2, {});
    const auto& sources = world.get<ModuleIndex<Sensors>>(root).entities;
    expect(sources.size() == 1, "wrong sensor count");
    const auto child = sources.front();
    near(world.get<SensorCoverage>(root).radar_range, 1000);
    world.get<Sensors>(child).enabled = false;
    refresh_sensors(world, root);
    near(world.get<SensorCoverage>(root).radar_range, 50);
    world.destroy(root);
    expect(!world.try_get<Sensors>(child) && !world.try_get<ModuleIndex<Sensors>>(root), "sensor leak");
}

void check_physical_targets() {
    auto scene = model_scene();
    auto catalog = std::make_shared<PrototypeCatalog>();
    scene.catalog = catalog;
    const auto shooter = model_fixture::armed(*catalog, model_fixture::vessel(*catalog));
    auto free = model_fixture::vessel(*catalog, 0);
    free.remove<FlightControlDefinition>();
    const auto debris = catalog->publish(std::move(free));
    const auto station = model_fixture::station(*catalog, 0, false, {{{}, 5}});
    scene.models = {{shooter, 11, 2, {10000, 0}, {}, 0, 0, {}},
        {shooter, 12, 2, {12500, 0}, {}, 0, 0, {}},
        {debris, 13, 2, {13500, 0}, {}, 0, 0, {}},
        model_fixture::orbit(station, 14, {15000, 0})};
    auto& systems = scene.universe.galaxies.front().star_systems;
    auto remote = systems.front();
    remote.id = 20;
    remote.celestial_bodies.front().id = 21;
    systems.push_back(std::move(remote));
    scene.models.push_back({debris, 15, 20, {11000, 0}, {}, 0, 0, {}});
    Asteroid rock;
    rock.id = 16;
    rock.current_system_id = 2;
    rock.motion = AsteroidMotion::Inertial;
    rock.body.position = {16000, 0};
    rock.body.mass = rock.body.inertia = 1000;
    scene.asteroids.push_back(rock);
    Simulation world(scene);
    expect(world.select_target(11).status == TargetSelectionStatus::Empty, "no self lock");
    expect(world.select_target(15).status == TargetSelectionStatus::Empty, "no remote lock");
    expect(world.select_target(16).status == TargetSelectionStatus::Acquired, "asteroid at sensor range");
    expect(world.select_target(14).status == TargetSelectionStatus::Acquired, "station lock");
    expect(world.select_target(13).status == TargetSelectionStatus::Acquired, "passive hull lock");
    expect(world.select_target({12500, 0}, 1).target_id == 12 && world.selected_target_in_range(), "ship lock");
    const auto shot = world.try_fire(WeaponType::HomingMissile);
    expect(shot.success && world.missiles().front().target == 12, "track a moving hull");
    expect(world.remove_model(12) && !world.selected_target_in_range(), "stale target out of range");
    world.step(constants::fixed_time_step, {});
    expect(!world.selected_target() && !world.missiles().front().target, "release dead lock and seeker");
}

void check_passive_isolation() {
    auto scene = model_scene();
    scene.active_ship = 0;
    scene.universe.galaxies.front().star_systems.front().celestial_bodies.front().mass = 1e22;
    auto catalog = std::make_shared<PrototypeCatalog>();
    scene.catalog = catalog;
    auto draft = model_fixture::vessel(*catalog, 0);
    const auto ship = catalog->publish(std::move(draft));
    auto passive = catalog->clone(ship, "Passive");
    passive.remove<FlightControlDefinition>();
    const auto debris = catalog->publish(std::move(passive));
    const Vec2 velocity{0, std::sqrt(constants::gravitational_constant * 1e22 / 1e7)};
    scene.models = {{ship, 11, 2, {1e7, 0}, velocity, 0, 0, {}}};
    Simulation world(scene);
    Simulation reference(scene);
    world.enable_isolated_coasting(true);
    const auto step = [&] {
        world.step(constants::fixed_time_step, {});
        reference.step(constants::fixed_time_step, {});
        expect((world.model_body(11)->position - reference.model_body(11)->position).length() < 1e-4,
            "coast agrees with detailed flight");
    };
    step();
    expect(world.coasting(11), "isolated ship coasts");
    const ModelPlacement body{debris, 0, 2, {1e7 + 30, 0}, velocity, 0, 0, {}};
    const auto id = world.spawn_model(body);
    expect(reference.spawn_model(body) == id, "consistent IDs");
    step();
    expect(!world.coasting(11) && world.coast_promotions().size() == 1, "passive hull wakes ship");
    expect(world.remove_model(id) && reference.remove_model(id), "remove passive hull");
    step();
    expect(world.coasting(11), "isolation resumes");
}

void passive_hull() {
    auto scene = model_scene();
    scene.active_ship = 0;
    auto catalog = std::make_shared<PrototypeCatalog>();
    scene.catalog = catalog;
    auto draft = catalog->create("Debris");
    draft.emplace<Hull>("Debris", 30.0, 18.0, 16.0);
    draft.emplace<MassDefinition>(rectangular_mass(1000, 30, 18));
    draft.emplace<CollisionShape>(std::vector<CircleCollider>{{{}, 5}});
    const auto debris = catalog->publish(std::move(draft));
    WorldRegistry registry;
    const auto root = catalog->spawn(registry, debris, 11, 2, {});
    expect(registry.try_get<BallisticMotion>(root) && !registry.try_get<FlightControl>(root)
        && !registry.try_get<Health>(root) && !registry.try_get<CargoManifest>(root)
        && !registry.try_get<WarpExecution>(root) && !registry.try_get<TargetLock>(root), "implicit abilities");

    auto active = catalog->clone(debris, "Pilot");
    active.emplace<FlightControlDefinition>();
    expect_throws<std::invalid_argument>([&] { catalog->publish(std::move(active)); }, "missing health");
    active.emplace<HealthDefinition>(100.0, 1000.0);
    active.emplace<OrbitControlDefinition>(0.0);
    expect_throws<std::invalid_argument>([&] { catalog->publish(std::move(active)); }, "two integrators");
    active.remove<OrbitControlDefinition>();
    const auto pilot = catalog->publish(std::move(active));
    auto fragile = catalog->clone(debris, "Probe");
    fragile.emplace<HealthDefinition>(100.0, 1000.0);
    const auto probe = catalog->publish(std::move(fragile));
    const auto base = model_fixture::station(*catalog, 0.0, false, {{{}, 5}});
    scene.models = {{debris, 11, 2, {10000, 0}, {120, 0}, 0, 0, {}},
        {debris, 12, 2, {20009, 0}, {}, 0, 0, {}}, model_fixture::orbit(base, 13, {20000, 0}),
        {probe, 14, 2, {17, 0}, {-240, 0}, 0, 0, {}},
        {debris, 15, 2, {30000, 0}, {120, 0}, 0, 0, {}}};
    Asteroid rock;
    rock.id = 16;
    rock.current_system_id = 2;
    rock.motion = AsteroidMotion::Inertial;
    rock.body.position = {30015.5, 0};
    rock.body.mass = rock.body.inertia = 1000;
    scene.asteroids.push_back(rock);
    Simulation world(scene);
    expect(world.spacecrafts().empty() && !world.active_spacecraft_id_value(), "debris became pilot");
    const auto id = world.spawn_model({debris, 0, 2, {40000, 0}, {120, 0}, 0, 0, {}});
    world.step(constants::fixed_time_step, {});
    near(world.model_body(11)->position.x, 10001);
    near(world.model_body(id)->position.x, 40001);
    expect(world.model_body(12)->position.x > 20009, "missed station");
    expect(world.model_body(15)->velocity.x < 119, "missed asteroid");
    bool hit = false;
    for (const auto& event : world.consume_events())
        hit |= event.entity_id == 14 && event.type == SimulationEventType::CelestialImpact;
    expect(hit, "missed celestial body");
    const auto controlled = world.spawn_model({pilot, 0, 2, {50000, 0}, {}, 0, 0, {}});
    expect(world.find_spacecraft(controlled) && !world.start_warp_route_for_ship(controlled, {}).success,
        "warp without drive");
}

void mobile_service() {
    auto scene = model_scene();
    NavigationBeacon beacon;
    beacon.id = 4;
    beacon.parent_body_id = 3;
    beacon.orbit.semi_major_axis = 1e7;
    beacon.activation_radius = 1500;
    beacon.safe_exit_radius = 500;
    scene.universe.galaxies.front().star_systems.front().navigation_beacons.push_back(beacon);
    auto catalog = std::make_shared<PrototypeCatalog>();
    scene.catalog = catalog;
    auto host = catalog->create("mobile depot");
    host.emplace<FlightControlDefinition>();
    host.emplace<Hull>(Hull{"depot", 80, 40, 1});
    host.emplace<CollisionShape>(CollisionShape{{{{25, 0}, 15}}});
    host.emplace<Classification>(Classification{"civilian", {"cargo"}});
    host.emplace<HealthDefinition>(100.0, 1.0);
    host.emplace<MassDefinition>(1000.0, Vec2{}, 100000.0);
    for (double limit : {80., 250., 320.}) {
        DockingPort bounded;
        bounded.maximum_ship_length = limit;
        expect(bounded.accepts_length(limit - .01) && bounded.accepts_length(limit)
            && !bounded.accepts_length(limit + .01), "port length contract");
    }
    DockingPort port;
    port.id = 7;
    port.name = "A";
    port.local_position = {60, 0};
    host.emplace<DockingPorts>(std::vector{port});
    const auto depot = catalog->publish(std::move(host));
    auto variant = catalog->clone(depot, "reclassified");
    variant.replace<Classification>(Classification{"military", {"armed"}});
    const auto other_depot = catalog->publish(std::move(variant));
    const auto client = catalog->publish(model_fixture::vessel(*catalog, 100));
    scene.models.push_back({client, 11, 2, {2e7, 0}, {}, 0, 0, 60});
    scene.models.push_back({depot, 12, 2, {1e7, 0}, {0, 10}, 0, 0, {}});
    scene.initial_docking.push_back({11, 12, 7});
    Simulation simulation(std::move(scene));
    const auto* carrier = simulation.find_spacecraft(12);
    expect(carrier && simulation.active_spacecraft().docked(), "mobile docking");
    expect(!simulation.find_station(12) && simulation.find_docking_host(12)
        && !simulation.toggle_stationkeeping(12), "mobile host gained orbital control");
    near(carrier->bounding_radius, 40);
    near(carrier->body.mass, 1000 + simulation.active_spacecraft().body.mass);
    expect(!simulation.remove_model(12), "occupied carrier removed");
    const auto start = carrier->body.position;
    simulation.step(constants::fixed_time_step, {});
    near(carrier->body.position.y - start.y, 10 * constants::fixed_time_step);
    AgentSimulation controller(simulation);
    const auto first = simulation.spawn_model({depot, 0, 2, {4e7, 0}, {0, 10}, 0, 0, {}});
    const auto second = simulation.spawn_model({other_depot, 0, 2, {4e7, 0}, {0, 10}, 0, 0, {}});
    simulation.step(constants::fixed_time_step, {});
    const auto a = *simulation.model_body(first);
    const auto b = *simulation.model_body(second);
    expect((a.position - b.position).length() > 0, "metadata cannot bypass contact");
    near((a.velocity - b.velocity).length(), 0);
    near((a.position.x + b.position.x) * 0.5, 4e7);
    expect(!simulation.try_fire_for(second, WeaponType::StandardMissile).success, "tags granted a launcher");
    expect(simulation.remove_model(first) && simulation.remove_model(second)
        && !simulation.find_docking_host(first) && !simulation.find_docking_host(second), "host index leaked");
    const auto other = simulation.spawn_model({client, 0, 2, {3e7, 0}, {}, 0, 0, 20});
    expect(simulation.remove_model(other), "controller blocked unrelated removal");
    expect(controller.add_service({12, 4, 100, 0}), "service registration");
    CivilianTask task{};
    task.id = 1;
    task.role = agents::Role::Service;
    task.service = StationServiceTask{11, agents::ServiceKind::Refuel};
    expect(controller.assign(12, task, 4), "service assignment");
    for (int step = 0; step < 20 && !controller.complete(12); ++step) {
        controller.tick(simulation.tick());
        simulation.step(constants::fixed_time_step, {});
    }
    expect(controller.complete(12), "mobile service incomplete");
    near(simulation.active_spacecraft().fuel_mass, 100);
    near(carrier->body.mass, 1000 + simulation.active_spacecraft().body.mass);
    task.id = 2;
    expect(controller.assign(12, task, 4), "cannot reassign finished service");
}

void autonomous_session() {
    auto scene = model_scene();
    scene.active_ship = 0;
    auto catalog = std::make_shared<PrototypeCatalog>();
    scene.catalog = catalog;
    const auto model = model_fixture::armed(*catalog, model_fixture::vessel(*catalog));
    auto platform = catalog->clone(model, "autonomous");
    platform.remove<FlightControlDefinition>();
    platform.emplace<OrbitControlDefinition>(0.0);
    scene.models.push_back({catalog->publish(std::move(platform)), 12, 2, {20000, 0}, {0, 120}, 0, 0, {}});

    auto invalid = scene;
    invalid.observer_system = 99;
    expect_throws<std::invalid_argument>([&] { Simulation bad(invalid); }, "invalid observer");
    auto disabled = scene;
    disabled.models.front().hit_points = 0;
    Simulation wreck(disabled);
    expect(!wreck.try_fire_for(12, WeaponType::StandardMissile).success
        && !wreck.station_access_for_ship(11, 12), "disabled host still offers services or weapons");
    Simulation world(scene);
    world.cycle_active_spacecraft();
    expect(!world.active_pilot() && world.active_star_system_id_value() == 2, "station-only startup");
    expect(!world.active_route() && !world.docking_solution().has_port && !world.try_toggle_docking().success,
        "pilotless docking");
    world.clear_target();
    world.set_selected_weapon(WeaponType::Railgun);
    expect(!world.selected_target() && !world.selected_target_in_range() && !world.try_fire(WeaponType::Railgun).success,
        "pilotless weapons");
    expect(!world.preview_warp_routes_to_beacon(99).success && !world.preview_free_warp(99, {}).success
        && !world.preview_hybrid_warp(99, {}).success && !world.start_warp_route({}).success
        && !world.cancel_warp_route(), "pilotless warp");
    world.step(constants::fixed_time_step, {});
    near(world.model_body(12)->position.y, 1);
    Simulation copy(world);
    expect(!copy.active_pilot() && copy.try_fire_for(12, WeaponType::StandardMissile).success,
        "station cannot fire independently");
    expect(world.missiles().empty(), "copy modified original");
    const auto id = world.spawn_model({model, 0, 2, {40000, 0}, {}, 0, 0, {}});
    expect(!world.active_pilot(), "implicit pilot on spawn");
    world.cycle_active_spacecraft();
    expect(world.active_pilot() && world.active_pilot()->id == id, "cannot select new pilot");
    world.release_pilot();
    expect(world.remove_model(id) && world.remove_model(12), "cannot remove last actor");
    world.step(constants::fixed_time_step, {});
    expect(!world.active_pilot() && world.stations().empty(), "empty session");
}

void armed_platform() {
    auto scene = model_scene();
    auto catalog = std::make_shared<PrototypeCatalog>();
    scene.catalog = catalog;
    const auto model = model_fixture::armed(*catalog, model_fixture::vessel(*catalog));
    auto platform = catalog->clone(model, "platform");
    platform.remove<FlightControlDefinition>();
    platform.emplace<OrbitControlDefinition>(0.0);
    platform.emplace<Classification>(Classification{"civilian", {"research"}});
    scene.models.push_back({model, 11, 2, {10000, 0}, {}, 0, 0, {}});
    scene.models.push_back({catalog->publish(std::move(platform)), 12, 2, {20000, 0}, {}, 0, 0, {}});
    Simulation simulation(std::move(scene));
    expect(simulation.find_station(12) && !simulation.find_spacecraft(12), "wrong orbit projection");
    const auto first = simulation.try_fire_for(12, WeaponType::StandardMissile);
    expect(first.success, "station cannot launch");
    near(simulation.model_body(*first.missile_id)->position.y, 3);
    expect(!simulation.try_fire_for(12, WeaponType::StandardMissile).success, "station cooldown");
    expect(simulation.try_fire_for(11, WeaponType::StandardMissile).success, "shared cooldown");
    Simulation copy(simulation);
    copy.step(constants::fixed_time_step, {});
    near(copy.model_body(12)->mass, simulation.model_body(12)->mass);
}

void launcher_independence() {
    auto scene = model_scene();
    auto catalog = std::make_shared<PrototypeCatalog>();
    scene.catalog = catalog;
    auto model = model_fixture::vessel(*catalog);
    model.mount("tube", model_fixture::launcher(*catalog, 1, {0, 3}));
    model.mount("lower", model_fixture::launcher(*catalog, 2));
    const auto ship = publish_armed(*catalog, std::move(model), {8, 0, 0}, MissileSpecification{}, {}, {});
    scene.models.push_back({ship, 11, 2, {10000, 0}, {}, 0, 0, {}});
    Simulation simulation(std::move(scene));
    const auto first = simulation.try_fire(WeaponType::StandardMissile);
    expect(first.success, "first launcher");
    near(simulation.model_body(*first.missile_id)->position.y, 6);
    const auto origin = simulation.active_spacecraft().world_point({});
    const auto second = simulation.try_fire(WeaponType::StandardMissile);
    expect(second.success, "second launcher");
    near(simulation.model_body(*second.missile_id)->position.y - origin.y, -4);
    expect(!simulation.try_fire(WeaponType::StandardMissile).success, "cooldown ignored");
}

void publication_and_tick() {
    auto catalog = std::make_shared<PrototypeCatalog>();
    auto motor = catalog->create("motor");
    motor.emplace<ModuleDefinition>(MountKind::Engine, Vec2{1, 1}, std::vector<Connection>{});
    motor.emplace<MassDefinition>(100.0, Vec2{}, 30.0);
    motor.emplace<EngineSpecification>(EngineSpecification{"main", EngineRole::Main, 1000, 400, 0, false, 0});
    const auto engine = catalog->publish(std::move(motor));
    const auto tank = make_tank(*catalog, 1000);
    auto hull = catalog->create("flight model");
    hull.emplace<FlightControlDefinition>();
    hull.emplace<Hull>(Hull{"test", 30, 20, 16});
    hull.emplace<HealthDefinition>(100.0, 1.0);
    hull.emplace<MassDefinition>(10000.0, Vec2{}, 1000.0);
    hull.emplace<MountPoints>(std::vector{
        tank_slot("tank", 2),
        MountPoint{"motor", MountKind::Engine, {-4, 6}, 0, 200, Vec2{1, 1}, {}}
    });
    hull.mount("tank", tank);
    hull.mount("motor", engine);
    const auto model = catalog->publish(std::move(hull));
    const auto station_model = model_fixture::station(*catalog);
    auto scene = model_scene();
    scene.catalog = catalog;
    scene.models = {{model, 11, 2, {2000, 0}, {40, 0}, 0, 0, 400}};
    Simulation simulation(scene);
    expect(simulation.model_of(11) == model && simulation.find_spacecraft(11) &&
        !simulation.active_spacecraft().warp_available() && !simulation.try_fire(WeaponType::StandardMissile).success,
        "published model spawns a controllable ship with its declared abilities");
    expect(!simulation.start_warp_route({}).success, "ship without drive refuses warp");
    const auto unavailable = simulation.preview_known_routes_for_ship(11, 1, 2, simulation.route_graph(), {});
    const auto unknown = simulation.preview_known_routes_for_ship(99, 1, 2, simulation.route_graph(), {});
    expect(!unavailable.success && !unknown.success && unavailable.error != unknown.error,
        "route preview distinguishes an absent ship from an absent drive");
    near(simulation.active_spacecraft().fuel_mass, 400);
    expect_throws<std::invalid_argument>([&] {
        simulation.spawn_model({model, 0, 99, {}, {}, 0, 0, {}});
    }, "missing model system");
    expect_throws<std::invalid_argument>([&] {
        simulation.spawn_model({model, 11, 2, {}, {}, 0, 0, {}});
    }, "duplicate model identity");
    expect_throws<std::invalid_argument>([&] {
        simulation.spawn_model({model, 0, 2, {}, {}, 0, 0, 1001});
    }, "overfilled spawn");
    expect_throws<std::invalid_argument>([&] {
        simulation.spawn_model({station_model, 0, 2, {}, {}, 0, 0, {}, StationPlacement{3, {}, true}});
    }, "runtime station requires a valid orbit when stationkeeping is enabled");
    expect(!simulation.find_station(12), "failed station insertion leaves no index entry");
    PrototypeCatalog foreign;
    const auto other = make_tank(foreign, 1000);
    expect_throws<std::invalid_argument>([&] {
        simulation.spawn_model({other, 0, 2, {}, {}, 0, 0, {}});
    }, "foreign catalog");
    const auto next = simulation.spawn_model({model, 0, 2, {3000, 0}, {}, 0, 0, 200});
    expect(next == 12, "failed spawn preserves next identity");
    Simulation snapshot(simulation);
    double before_x = simulation.active_spacecraft().body.position.x;
    simulation.step(constants::fixed_time_step, {.central_engine = true});
    expect(simulation.active_spacecraft().body.position.x > before_x &&
        simulation.active_spacecraft().body.angular_velocity < 0 &&
        simulation.active_spacecraft().fuel_mass < 400 &&
        simulation.active_spacecraft().engines.front().actual_thrust == 1000,
        "ordinary tick applies mounted thrust and consumes stock");
    near(simulation.find_spacecraft(next)->fuel_mass, 200);
    near(snapshot.active_spacecraft().fuel_mass, 400);
    const auto working = simulation.active_spacecraft().engines.front();
    const auto idle = simulation.find_spacecraft(next)->engines.front();
    const auto saved = snapshot.active_spacecraft().engines.front();
    expect(&working.maximum_thrust == &idle.maximum_thrust && &working.maximum_thrust == &saved.maximum_thrust,
        "instances and snapshots share the engine specification");
    expect(!idle.active && !saved.active && idle.actual_thrust == 0 && saved.actual_thrust == 0,
        "changing thrust does not affect a second installation or a snapshot");
    expect(simulation.remove_model(next) && !simulation.find_spacecraft(next) && !simulation.model_of(next)
        && snapshot.find_spacecraft(next), "removal has independent ownership");
    const auto before_failure = simulation.session_generation();
    const auto published = catalog->matching<>();
    expect(catalog->matching<Hull>().size() == 2, "shared geometry for ship and station");
    auto rejected = scene;
    rejected.models[0].fuel = 1001;
    expect_throws<std::invalid_argument>([&] { simulation.reset(rejected, 71); }, "atomic model reset");
    expect(simulation.session_generation() == before_failure && simulation.tick() == 1
        && simulation.model_of(11) == model && catalog->matching<>() == published,
        "failed reset preserves the runtime world and source catalog");
}

void fill_and_empty_components() {
    PrototypeCatalog catalog;
    const auto left = make_tank(catalog, 300.0);
    const auto right = make_tank(catalog, 100.0);
    const auto cargo_model = [&](std::uint64_t capacity, double unit_mass) {
        auto hold = catalog.create("hold");
        hold.emplace<ModuleDefinition>(MountKind::Cargo, Vec2{1, 1}, std::vector<Connection>{});
        hold.emplace<MassDefinition>(10.0, Vec2{}, 2.0);
        hold.emplace<CargoDefinition>(capacity, unit_mass);
        return catalog.publish(std::move(hold));
    };
    auto hull = catalog.create("freighter");
    hull.emplace<MassDefinition>(1000.0, Vec2{}, 700.0);
    hull.emplace<MountPoints>(std::vector{
        tank_slot("port tank", 2), tank_slot("starboard tank", -2),
        MountPoint{"forward hold", MountKind::Cargo, {2, 0}, 0, {}, {}, {}},
        MountPoint{"aft hold", MountKind::Cargo, {-3, 0}, 0, {}, {}, {}}
    });
    hull.mount("port tank", left);
    hull.mount("starboard tank", right);
    hull.mount("forward hold", cargo_model(2, 15.0));
    hull.mount("aft hold", cargo_model(3, 21.0));
    WorldRegistry world;
    const auto root = catalog.spawn(world, catalog.publish(std::move(hull)), 1, 2, {});
    const auto& state = world.get<AssemblyMass>(root);
    const auto& totals = world.get<AssemblyResources>(root).totals;
    const auto& motion = world.get<Kinematics>(root);
    const auto origin = state.world_point(motion, {});
    const auto mass = world.get<RigidBody>(root).mass;
    set_assembly_fuel(world, root, 40);
    set_assembly_fuel(world, root, 200);
    const auto& parts = world.get<MountedModules>(root).children;
    near(world.get<FuelTank>(parts[0]).fuel_mass, 150);
    near(world.get<FuelTank>(parts[1]).fuel_mass, 50);
    expect(set_assembly_cargo(world, root, 4), "partial load uses both holds");
    expect(world.get<CargoHold>(parts[2]).cargo_lots == 2 && world.get<CargoHold>(parts[3]).cargo_lots == 2,
        "first hold fills before the second");
    near(world.get<RigidBody>(root).mass, mass - 200 + 72);
    expect(!set_assembly_cargo(world, root, 6) && totals.cargo_lots == 4, "overfill is atomic");
    expect(set_assembly_cargo(world, root, 5) && totals.cargo_lots == totals.cargo_capacity, "both holds full");
    expect(set_assembly_cargo(world, root, 0) && totals.cargo_lots == 0, "unload clears both holds");
    set_assembly_fuel(world, root, 400);
    near(world.get<RigidBody>(root).mass, mass);
    near((state.world_point(motion, {}) - origin).length(), 0);
}

double conserved_shot(WeaponType type, double boost) {
    auto scene = model_scene();
    auto catalog = std::make_shared<PrototypeCatalog>();
    scene.catalog = catalog;
    auto ship = model_fixture::vessel(*catalog);
    ship.mount("gun", publish_module(*catalog, "Short barrel", MountKind::Turret,
        TurretSpecification{constants::pi / 2, 4.5}));
    scene.models.push_back({model_fixture::armed(*catalog, std::move(ship), 2),
        11, 2, {2000, 100}, {40 + boost, -3}, 0, 0.04, {}});
    Asteroid rock;
    rock.id = 12;
    rock.current_system_id = 2;
    rock.motion = AsteroidMotion::Inertial;
    rock.body.position = {3000, 100};
    rock.body.velocity = scene.models.front().velocity;
    rock.radius = 2;
    scene.asteroids.push_back(rock);
    Simulation simulation(std::move(scene));
    expect(simulation.select_target(12).status == TargetSelectionStatus::Acquired, "moving shot target");
    const RigidBody2D before = simulation.active_spacecraft().body;
    const auto muzzle = simulation.active_spacecraft().world_point({2, 1}) + rotated({4.5, 0}, before.angle);
    const auto launched = simulation.try_fire(type);
    expect(launched.success, "munition launches");
    const auto round = *simulation.model_body(type == WeaponType::Railgun ? *launched.projectile_id : *launched.missile_id);
    if (type == WeaponType::Railgun) near((round.position - muzzle).length(), 0);
    const RigidBody2D remaining = simulation.active_spacecraft().body;
    const auto center = ((remaining.position - before.position) * remaining.mass +
        (round.position - before.position) * round.mass).length();
    expect(center < 1e-7, "separation conserves the first mass moment");
    const auto impulse_error = (remaining.velocity * remaining.mass + round.velocity * round.mass -
        before.velocity * before.mass).length();
    expect(impulse_error < 1e-7, "separation conserves linear momentum");
    const auto angular = [&](const auto& body) {
        return cross(body.position - before.position, (body.velocity - before.velocity) * body.mass)
            + body.inertia * body.angular_velocity;
    };
    expect(std::abs(angular(remaining) + angular(round) - angular(before)) < 1e-7,
        "separation conserves angular momentum");
    return remaining.angular_velocity;
}

} // namespace

int main() {
    return graph_tests::run([] {
        composition_contracts();
        check_physical_targets();
        check_passive_isolation();
        passive_hull();
        mobile_service();
        launcher_independence();
        autonomous_session();
        armed_platform();
        mounting_rules();
        composition();
        propulsion();
        nested_mass();
        rollback();
        publication_and_tick();
        fill_and_empty_components();
        for (auto type : {WeaponType::StandardMissile, WeaponType::Railgun}) {
            near(conserved_shot(type, 0), conserved_shot(type, 1000));
        }
    });
}
