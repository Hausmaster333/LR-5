#include "model_fixture.hpp"
#include "graph_test_support.hpp"
#include "world_geometry_fixture.hpp"

#include "sim/agents/agent_simulation.hpp"
#include "worldgen/world.hpp"

#include <type_traits>
#include <utility>

namespace {

using graph_tests::expect;

constexpr std::uint32_t client_id = 10;
constexpr std::uint32_t station_id = 12;
constexpr std::uint32_t beacon_id = 4;
constexpr double starting_fuel = 60.0;

sim::WorldDefinition station_scene(bool docked = true) {
    sim::WorldDefinition world;
    sim::StarSystem system;
    system.id = 2;

    sim::CelestialBody star;
    star.id = 3;
    star.type = sim::CelestialBodyType::Star;
    star.mass = 1e17;
    star.radius = 1e5;
    system.celestial_bodies.push_back(star);

    sim::NavigationBeacon beacon;
    beacon.id = beacon_id;
    beacon.parent_body_id = star.id;
    beacon.orbit.semi_major_axis = 1e7;
    beacon.activation_radius = 1500;
    beacon.safe_exit_radius = 500;
    system.navigation_beacons.push_back(beacon);

    sim::Galaxy galaxy;
    galaxy.id = 1;
    galaxy.star_systems.push_back(std::move(system));
    world.universe.galaxies.push_back(std::move(galaxy));

    auto catalog = std::make_shared<sim::PrototypeCatalog>();
    world.catalog = catalog;
    world.active_ship = client_id;
    const auto client = catalog->publish(model_fixture::vessel(*catalog, 100));
    world.models.push_back({client, client_id, 2, {2e7, 0}, {}, 0, 0, starting_fuel});
    world.models.push_back(model_fixture::orbit(model_fixture::station(*catalog), station_id, {1e7, 0}));
    if (docked) world.initial_docking.push_back({client_id, station_id, 0});
    return world;
}

void configure_service(sim::AgentSimulation& agents) {
    expect(agents.add_service({station_id, beacon_id, 100, 0}), "configured station service");
}

void assign_service(sim::AgentSimulation& agents) {
    sim::CivilianTask task{};
    task.id = 1;
    task.role = agents::Role::Service;
    task.service = sim::StationServiceTask{client_id, agents::ServiceKind::Refuel};
    expect(agents.assign(station_id, std::move(task), beacon_id), "station assigned as actor");
}

void expect_no_effect(const sim::Simulation& world, const sim::AgentSimulation& agents) {
    expect(world.active_spacecraft().fuel_mass == starting_fuel && !agents.complete(station_id),
        "rejected service leaves the client unchanged");
}

void station_acts() {
    sim::Simulation world(station_scene());
    sim::AgentSimulation controller(world, {24, true, true});
    configure_service(controller);
    assign_service(controller);
    expect(!world.find_spacecraft(station_id) && !controller.inspect(client_id), "only the station has an agent");

    const double mass = world.active_spacecraft().body.mass;
    controller.tick(0);
    const auto selected = controller.inspection(station_id);
    expect(selected && selected->last_plan == search::SearchStatus::Found &&
        selected->action == agents::ActionKind::Refuel, "station chooses the ordinary service action through GOAP");

    sim::Simulation snapshot(world);
    expect(snapshot.active_spacecraft().fuel_mass == starting_fuel, "copy has independent physical stocks");
    controller.tick(1);
    controller.tick(2);
    expect(controller.complete(station_id) && world.active_spacecraft().fuel_mass == 100 &&
        world.active_spacecraft().body.mass == mass + 40 &&
        snapshot.active_spacecraft().fuel_mass == starting_fuel, "station completes one conserved refuel");

    sim::AgentSimulation copied_controller(snapshot);
    configure_service(copied_controller);
    assign_service(copied_controller);
}

void blocks_unavailable_service() {
    sim::Simulation flying(station_scene(false));
    sim::AgentSimulation controller(flying);
    configure_service(controller);
    assign_service(controller);
    controller.tick(0);
    controller.tick(1);
    expect_no_effect(flying, controller);
    expect(!controller.inspection(station_id)->action, "a flying client yields no available refuel action");

    sim::Simulation departed(station_scene());
    sim::AgentSimulation pending(departed);
    configure_service(pending);
    assign_service(pending);
    pending.tick(0);
    expect(pending.inspection(station_id)->action == agents::ActionKind::Refuel, "refuel action accepted");
    expect(departed.try_toggle_docking_for_ship(client_id, station_id).success, "client leaves the port");
    pending.tick(1);
    expect_no_effect(departed, pending);

    sim::Simulation handoff(station_scene());
    sim::AgentSimulation revoked(handoff);
    configure_service(revoked);
    assign_service(revoked);
    revoked.tick(0);
    expect(revoked.request_control(station_id, agents::Controller::Player), "station handoff queued");
    revoked.tick(1);
    expect_no_effect(handoff, revoked);

    sim::Simulation unavailable(station_scene());
    sim::AgentSimulation disabled(unavailable);
    configure_service(disabled);
    assign_service(disabled);
    disabled.tick(0);
    expect(disabled.set_service_enabled(station_id, agents::ServiceKind::Refuel, false), "service switched off");
    disabled.tick(1);
    expect_no_effect(unavailable, disabled);
}

void station_repairs() {
    auto scene = station_scene();
    scene.models.front().hit_points = 75;
    sim::Simulation world(std::move(scene));
    sim::AgentSimulation controller(world);
    expect(controller.add_service({station_id, beacon_id, 0, 25}), "repair service configured");
    sim::CivilianTask task{};
    task.id = 2;
    task.role = agents::Role::Service;
    task.use_a_star = true;
    task.service = sim::StationServiceTask{client_id, agents::ServiceKind::Repair};
    expect(controller.assign(station_id, task, beacon_id), "station assigned repair");
    controller.tick(0);
    expect(controller.inspection(station_id)->action == agents::ActionKind::Repair, "A* chose repair");
    controller.tick(1);
    expect(controller.complete(station_id) && world.active_spacecraft().hit_points == 100 &&
        world.active_spacecraft().fuel_mass == starting_fuel, "repair preserves fuel");
}

void controller_lifetime() {
    sim::Simulation world(station_scene());
    {
        sim::AgentSimulation active(world);
        configure_service(active);
        active.tick(0);
        active.tick(1);
        expect(!active.inspect(station_id) && world.active_spacecraft().fuel_mass == starting_fuel,
            "station with a service keeps its ordinary behavior until assigned");
        assign_service(active);
        bool duplicate_refused = false;
        try {
            sim::AgentSimulation duplicate(world);
        } catch (const std::logic_error&) {
            duplicate_refused = true;
        }
        expect(duplicate_refused && active.inspect(station_id), "second controller cannot replace live components");
    }
    sim::AgentSimulation replacement(world);
    configure_service(replacement);
    assign_service(replacement);
    replacement.tick(0);
    replacement.tick(1);
    expect(replacement.complete(station_id), "new controller can assign the same station after cleanup");
}

void import_preserves_reservations() {
    sim::Simulation world(station_scene());
    sim::AgentSimulation controller(world);
    configure_service(controller);
    assign_service(controller);
    controller.tick(0);

    const auto* client = world.find_spacecraft(client_id);
    const auto* station = world.find_station(station_id);
    const auto revision = world.route_graph().revision();
    worldgen::World region;
    region.systems = {{{10, {0, 0}}, 7, "first", false}, {{20, {1, 0}}, 7, "second", false}};
    region.connections = {{10, 20, 1, true}};

    auto broken = region;
    broken.systems.back().name.clear();
    bool refused = false;
    try {
        world.install_generated_region(broken);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    expect(refused && world.route_graph().revision() == revision && world.find_spacecraft(client_id) == client &&
        world.find_station(station_id) == station && controller.inspection(station_id)->action == agents::ActionKind::Refuel,
        "failed import preserves references, active order and topology");

    sim::Simulation oracle(world);
    const auto expected = oracle.install_generated_region(region);
    const auto actual = world.install_generated_region(region);
    expect(actual.front().beacon_id == expected.front().beacon_id && world.find_spacecraft(client_id) == client &&
        world.find_station(station_id) == station, "import preserves live body references and the next external ID");
    controller.tick(1);
    expect(controller.complete(station_id) && client->fuel_mass == 100,
        "service reservation survives publication and takes effect once");

    const auto& edges = world.route_graph().edges();
    expect(edges.size() == 2 && edges.front().departure_gate_id != edges.back().departure_gate_id &&
        edges.front().departure_gate_id == edges.back().arrival_gate_id &&
        edges.front().arrival_gate_id == edges.back().departure_gate_id,
        "both directions connect the same two installations");
    world.set_gate_policy(edges.front().departure_gate_id, {factions::AccessPolicy::OwnerOnly, 1});
    world.set_ship_faction(client_id, 2);
    expect(world.gate_owner(edges.front().departure_gate_id) == 1 && !world.gate_owner(edges.back().departure_gate_id) &&
        !world.edge_access_for_ship(client_id, edges.front()) && !world.edge_access_for_ship(client_id, edges.back()),
        "gate component controls access in both directions");
}

void equipment_copy_and_lookup() {
    auto scene = station_scene(false);
    auto catalog = scene.catalog->snapshot();
    auto vessel = catalog->clone(scene.models.front().model, "Powered");
    vessel.mount("main", model_fixture::motor(*catalog));
    vessel.mount("gun", model_fixture::turret(*catalog));
    scene.models.front().model = catalog->publish(std::move(vessel));
    scene.catalog = catalog;
    sim::Simulation world(std::move(scene));
    sim::Simulation copy(world);
    sim::ControlState controls;
    controls.central_engine = true;
    world.step(sim::constants::fixed_time_step, controls);
    expect(world.active_spacecraft().engines.front().actual_thrust > 0 &&
        copy.active_spacecraft().engines.front().actual_thrust == 0 &&
        world.active_spacecraft().fuel_mass < copy.active_spacecraft().fuel_mass &&
        copy.active_spacecraft().turrets.size() == 1, "equipment state belongs to each copied registry");

    sim::Asteroid rock;
    rock.id = 90;
    rock.current_system_id = 2;
    rock.motion = sim::AsteroidMotion::Inertial;
    rock.body.position = world.active_spacecraft().body.position + sim::Vec2{100, 0};
    sim::WorldGeometryFixture::insert_asteroid(world, rock);
    rock.id = 91;
    sim::WorldGeometryFixture::insert_asteroid(world, rock);
    sim::WorldGeometryFixture::clear_asteroids(world, 2);
    rock.id = 92;
    sim::WorldGeometryFixture::insert_asteroid(world, rock);
    expect(world.select_target(90).status == sim::TargetSelectionStatus::Empty &&
        world.select_target(91).status == sim::TargetSelectionStatus::Empty &&
        world.select_target(92).status == sim::TargetSelectionStatus::Acquired &&
        copy.asteroids().empty(), "removed external IDs cannot resolve a reused slot");
}

void equipment_ownership() {
    sim::WorldRegistry world;
    sim::ObjectCollection<sim::FlightControl, sim::SpacecraftView> ships;
    sim::PrototypeCatalog catalog;
    auto vessel = model_fixture::vessel(catalog);
    const auto motor = model_fixture::motor(catalog);
    vessel.mount("main", motor);
    vessel.mount("aux", motor);
    vessel.mount("gun", model_fixture::turret(catalog));
    const auto model = catalog.publish(std::move(vessel));
    ships.index_registered(world, catalog.spawn(world, model, client_id, 2, {}));
    const auto parent = world.resolve(client_id);
    const auto equipment = world.get<sim::Propulsion>(parent);
    const auto first = equipment.engines.front();
    const auto second = equipment.engines.back();
    const auto turret = world.get<sim::ModuleIndex<sim::TurretAim>>(parent).entities.front();
    expect(first != second && first != turret && turret != second, "each module has a unique handle");
    for (auto part : {first, second, turret}) {
        expect(world.try_get<sim::Attachment>(part) && !world.try_get<sim::Identity>(part) &&
            std::get<sim::Contained>(world.get<sim::Location>(part).value).parent == parent,
            "module has a mount and a parent without consuming an external ID");
    }
    world.get<sim::EngineThrust>(second).actual_thrust = 42.0;
    expect(ships.front().engines[1].actual_thrust == 42.0, "module state is read directly from the registry");
    ships.erase_if(world, [](const auto&) { return true; });
    expect(!ships.find(parent) && world.resolve(client_id) == ecs::null_entity, "owner indexes released");
    ships.index_registered(world, catalog.spawn(world, model, client_id, 2, {}));
    for (auto stale : {first, second, turret}) {
        expect(!world.try_get<sim::Attachment>(stale) && !world.try_get<sim::Location>(stale),
            "old handles cannot resolve replacement equipment");
    }
}

void previous_attitude() {
    sim::Simulation world(station_scene(false));
    auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    ship.body.angle = 0.2;
    ship.body.angular_velocity = 0.8;
    auto& station = sim::WorldGeometryFixture::station_for_setup(world, station_id);
    station.body.angle = 0.3;
    station.body.angular_velocity = 0.4;
    world.step(sim::constants::fixed_time_step, {});
    expect(ship.previous_angle == 0.2 && ship.body.angle != ship.previous_angle &&
        station.previous_angle == 0.3 && station.body.angle != station.previous_angle,
        "moving bodies preserve the angle at the beginning of the step");
}

static_assert(!std::is_assignable_v<decltype((std::declval<sim::Simulation&>().active_spacecraft().body.mass)), double>);
static_assert(!std::is_assignable_v<decltype((std::declval<sim::Simulation&>().stations().front().body.position.x)), double>);
static_assert(!std::is_assignable_v<decltype((std::declval<sim::Simulation&>().active_spacecraft().fuel_mass)), double>);
static_assert(!std::is_assignable_v<decltype((std::declval<sim::Simulation&>().active_spacecraft().engines[0].actual_thrust)), double>);

} // namespace

int main() {
    return graph_tests::run([] {
        station_acts();
        station_repairs();
        blocks_unavailable_service();
        controller_lifetime();
        previous_attitude();
        import_preserves_reservations();
        equipment_copy_and_lookup();
        equipment_ownership();
    });
}
