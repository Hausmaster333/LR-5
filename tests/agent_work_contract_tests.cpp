#include "world_geometry_fixture.hpp"
#include "support/test_world.hpp"
#include <iostream>
#include <sim/agents/agent_simulation.hpp>
#include <worldgen/world.hpp>

#include <algorithm>
#include <array>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

const sim::BeaconRead& named(const sim::Simulation& world, std::string_view name) {
    const auto& beacons = fixtures::require_home_system(world).navigation_beacons;
    const auto result = std::ranges::find(beacons, name, [](const auto& object) -> decltype(auto) { return (object.name); });
    require(result != beacons.end(), "fixture beacon not found");
    return *result;
}

void put_at(sim::SpacecraftWrite& ship, const sim::BeaconRead& point, sim::Vec2 shift = {}) {
    ship.body.position = ship.previous_position = point.body.position + shift;
    ship.body.velocity = point.body.velocity;
}

void observation_range() {
    using namespace agents;
    for (double origin : {1e12 + 500.0, -1e12 - 500.0, 50 * sim::constants::astronomical_unit}) {
        std::vector<Contact> fixtures{{3, 5, {origin + 100, -90}, ContactKind::Asteroid},
            {1, 5, {origin, -90}, ContactKind::Ship}, {6, 9, {origin, -90}, ContactKind::Ship},
            {7, 5, {origin + 101, -90}, ContactKind::Ship}, {2, 5, {origin, -90}, ContactKind::Station}};
        const OwnState own{1, 5, {origin, -90}, 0, 0, 1, true, 0};
        for (const auto radius : {0.0, 100.0, 99.0, 101.0}) {
            std::vector<std::uint32_t> oracle;
            for (const auto& fixture : fixtures) if (fixture.scene == 5 && fixture.id != own.ship &&
                std::hypot(fixture.position.x - own.position.x, fixture.position.y - own.position.y) <= radius)
                oracle.push_back(fixture.id);
            std::ranges::sort(oracle);
            for (auto rep : {0, 1}) {
                static_cast<void>(rep);
                const ObservationFrame frame(fixtures);
                const auto actual = frame.sense_checked(own, radius);
                std::vector<std::uint32_t> ids;
                for (const auto& contact : actual.contacts) ids.push_back(contact.id);
                require(actual.status == ObservationStatus::Valid && ids == oracle, "T02 physical radius and ordering");
                std::ranges::reverse(fixtures);
            }
        }
        // Одна и та же граница дальности по обе стороны порога пространственного индекса.
        for (auto count : {128U, 129U, 512U, 513U, 1024U}) {
            auto dense = fixtures;
            for (unsigned i = 4; i < count; ++i)
                dense.push_back({1000 + i, 5, {origin + 1000 + i, -90}, ContactKind::Ship});
            std::ranges::reverse(dense);
            const auto contacts = ObservationFrame(dense).sense(own, 100);
            require(contacts.size() == 2 && contacts[0].id == 2 && contacts[1].id == 3,
                "same contacts for dense and sparse scenes");
            const ObservationFrame frame(dense);
            const auto compact = frame.sense_checked(own, 3000, ContactDetail::CountShips);
            const auto full = frame.sense_checked(own, 3000);
            require(compact.status == ObservationStatus::Valid && compact.visible == count - 1 &&
                full.contacts.size() == compact.visible && full.visible == compact.visible &&
                compact.contacts.size() == 2 && compact.contacts[0].id == 2 && compact.contacts[1].id == 3,
                "compact scan counts visible ships and keeps ordered non-ship contacts");
            dense.push_back({3, 10, {0, 0}, ContactKind::Ship});
            bool rejected = false;
            try {
                const ObservationFrame duplicate(dense);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require(rejected, "contact IDs remain unique across scenes");
        }
        auto bad = own;
        bad.position.x = std::numeric_limits<double>::quiet_NaN();
        require(ObservationFrame(fixtures).sense_checked(bad, 100).status == ObservationStatus::InvalidObserver,
            "T03 invalid observer is not empty success");
        fixtures.push_back({9, 5, {2e15, 0}, ContactKind::Asteroid});
        require(ObservationFrame(fixtures).sense_checked(own, 100).status == ObservationStatus::InvalidContact,
            "T03 invalid scene position is not empty success");
    }
}

void observation_and_survey() {
    for (const auto name : {"Source: beacon 1", "Hub: beacon 1", "Outer: beacon 1", "Edge: beacon 1"}) {
        auto world = fixtures::port_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(world);
        const auto& point = named(world, name);
        const auto scout_id = world.spacecrafts().at(1).id;
        const auto other_id = world.active_spacecraft_id_value();
        if (world.find_spacecraft(scout_id)->docked()) world.try_toggle_docking_for_ship(scout_id);
        if (world.find_spacecraft(other_id)->docked()) world.try_toggle_docking_for_ship(other_id);
        auto& scout = *sim::WorldGeometryFixture::find_ship_for_setup(world, scout_id);
        auto& other = *sim::WorldGeometryFixture::find_ship_for_setup(world, other_id);
        put_at(scout, point);
        put_at(other, point, {1000, 0});
        sim::WorldGeometryFixture::set_radar_for_setup(world, scout.id, 25000);
        sim::Asteroid obstacle{};
        obstacle.id = 900001;
        obstacle.alive = true;
        obstacle.current_system_id = scout.current_system_id;
        obstacle.body.position = obstacle.previous_position = point.body.position + sim::Vec2{90, 0};
        obstacle.body.velocity = point.body.velocity;
        sim::WorldGeometryFixture::insert_asteroid(world, obstacle);
        sim::AgentSimulation controller(world);
        require(controller.assign(scout_id, {1, agents::Role::Scout, 0, {point.id}}, point.id), "survey assigned");
        controller.tick(0);
        require(controller.inspection(scout_id)->contacts == 2 && !controller.complete(scout_id),
            "T01 radar stays in physical scene and an asteroid blocks survey");
        sim::WorldGeometryFixture::clear_asteroids(world);
        world.step(sim::constants::fixed_time_step,{});
        put_at(scout, point);
        sim::WorldGeometryFixture::admit_test_transit(world, other.id);
        obstacle.body.position = obstacle.previous_position = point.body.position + sim::Vec2{110, 0};
        sim::WorldGeometryFixture::insert_asteroid(world, obstacle);
        controller.tick(world.tick());
        require(controller.inspection(scout_id)->contacts == 1 && controller.complete(scout_id),
            "T03 same object identity changes facts; admitted ship is not a contact");
    }
}

void exact_work_boundary_and_cargo_phases() {
    {
        auto world = fixtures::port_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(world);
        const auto id = world.spacecrafts().at(1).id;
        auto& ship = *sim::WorldGeometryFixture::find_ship_for_setup(world, id);
        if (ship.docked()) world.try_toggle_docking_for_ship(id);
        const auto& point = named(world, "Edge: beacon 1");
        put_at(ship, point);
        sim::WorldGeometryFixture::set_radar_for_setup(world, ship.id, 25'000);
        sim::Asteroid rock{};
        rock.id = 900001;
        rock.alive = true;
        rock.current_system_id = ship.current_system_id;
        rock.body.position = rock.previous_position = point.body.position + sim::Vec2{100, 0};
        // Проверяем только границу разведки. Нулевая скорость относительно
        // звезды превращала этот астероид во встречную угрозу на орбите.
        rock.body.velocity = point.body.velocity;
        require((rock.body.position - point.body.position).length() == 100, "T02 exact fixture distance");
        sim::WorldGeometryFixture::insert_asteroid(world, rock);
        sim::AgentSimulation controller(world);
        require(controller.assign(id, {11, agents::Role::Scout, 0, {point.id}}, point.id), "T02 assign");
        controller.tick(0);
        require(controller.inspection(id)->contacts != 0 && controller.complete(id),
            "T02 an asteroid at exactly 100 m is sensed but does not block the survey");
    }
    {
        auto world = fixtures::port_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(world);
        const auto id = world.spacecrafts().at(1).id;
        auto& ship = *sim::WorldGeometryFixture::find_ship_for_setup(world, id);
        if (ship.docked()) world.try_toggle_docking_for_ship(id);
        const auto& point = named(world, "Source: beacon 1");
        put_at(ship, point);
        sim::AgentSimulation controller(world);
        require(controller.assign(id, {12, agents::Role::Cargo, point.id, {point.id}}, point.id), "T05 assign");
        controller.tick(0); // Первый допустимый эффект в общей точке — только Load.
        require(!controller.complete(id) && controller.visited(id).empty(), "T05 Load is not Deliver");
        world.step(sim::constants::fixed_time_step,{});
        put_at(ship, point, {point.activation_radius + 10'000, 0});
        for (unsigned i = 0; i != 30; ++i) {
            controller.tick(world.tick());
            world.step(sim::constants::fixed_time_step,{});
        }
        require(!controller.complete(id) && controller.visited(id).empty(), "T05 no delivery outside the work zone");
        put_at(ship, point);
        for (unsigned i = 0; i != 10; ++i) {
            controller.tick(world.tick());
            world.step(sim::constants::fixed_time_step,{});
        }
        require(controller.complete(id) && controller.visited(id) == std::vector{point.id},
            "T05 delivery resumes and commits once after returning");
    }
}

void real_presence_and_service_targets() {
    constexpr unsigned ticks_per_round = 120;
    for (const auto role : {agents::Role::Scout, agents::Role::Cargo}) {
        auto world = fixtures::port_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(world);
        const auto id = world.spacecrafts().at(1).id;
        if (world.find_spacecraft(id)->docked()) world.try_toggle_docking_for_ship(id);
        const auto& point = named(world, "Source: beacon 1");
        auto& ship = *sim::WorldGeometryFixture::find_ship_for_setup(world, id);
        sim::AgentSimulation controller(world);
        require(controller.assign(id, {1, role, point.id, {point.id}}, point.id), "assign local work");
        const auto other = role == agents::Role::Scout ? agents::Role::Cargo : agents::Role::Scout;
        require(!controller.assign(id, {2, other, point.id, {point.id}}, point.id), "unfinished job retains its role");
        put_at(ship, point, {point.activation_radius + 10000, 0});
        for (unsigned i = 0; i < ticks_per_round; ++i) {
            controller.tick(world.tick());
            world.step(sim::constants::fixed_time_step,{});
        }
        require(!controller.complete(id) && controller.visited(id).empty() && !ship.warp_drive.active(),
            "T04/T05 an out-of-range stored anchor is not physical presence");
        put_at(ship, point);
        for (unsigned i = 0; i < 10 && !controller.complete(id); ++i) {
            controller.tick(world.tick());
            world.step(sim::constants::fixed_time_step,{});
        }
        require(controller.complete(id) && controller.visited(id) == std::vector{point.id},
            "T04/T05 legitimate return enables exactly one work effect");
        const auto activity = controller.activity(id);
        const auto effect = role == agents::Role::Scout ? agents::ActionKind::Survey : agents::ActionKind::Deliver;
        require(activity && activity->complete && !activity->log.empty() &&
            activity->log.back().kind == effect && activity->log.back().target == point.id &&
            activity->log.back().outcome == agents::ActionOutcome::Succeeded, "instant effects enter the agent log");
        const auto previous_count = activity->log.size();
        require(controller.assign(id, {2, other, point.id, {point.id}}, point.id) &&
            controller.inspect(id)->role == other && controller.visited(id).empty(), "completed worker changes role");
        const auto replacement = controller.activity(id);
        require(replacement && replacement->steps.empty() && replacement->log.size() == previous_count &&
            replacement->goal_beacon == point.id, "new task keeps journal and replaces goal and plan");
        for (unsigned i = 0; i < 10 && !controller.complete(id); ++i) {
            controller.tick(world.tick());
            world.step(sim::constants::fixed_time_step,{});
        }
        require(controller.complete(id), "replacement job completes");
        for (unsigned task = 3; task <= 12; ++task) {
            require(controller.assign(id, {task, agents::Role::Scout, point.id, {point.id}}, point.id),
                "repeat survey");
            for (unsigned i = 0; i < 10 && !controller.complete(id); ++i) {
                controller.tick(world.tick());
                world.step(sim::constants::fixed_time_step,{});
            }
            require(controller.complete(id), "repeat survey finishes");
        }
        const auto recent = controller.activity(id);
        require(recent && recent->log.size() == 8 && recent->log.front().tick < recent->log.back().tick &&
            recent->log.back().kind == agents::ActionKind::Survey, "keep eight most recent actions in order");
    }
    for (bool service : {false,true}) {
        auto world = fixtures::port_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(world);
        const auto id = world.spacecrafts().at(1).id;
        if (world.find_spacecraft(id)->docked()) world.try_toggle_docking_for_ship(id);
        const auto& origin = named(world, "Hub: beacon 1");
        const auto& target = named(world, "Source: beacon 1");
        auto& ship = *sim::WorldGeometryFixture::find_ship_for_setup(world, id);
        put_at(ship, origin);
        ship.set_fuel(ship.maximum_fuel_mass - 1);
        sim::AgentSimulation controller(world);
        if (service) require(controller.add_service({fixtures::require_home_station(world).id, origin.id, 1000, 100}),
            "service at start");
        require(controller.assign(id, {1, agents::Role::Scout, 0, {target.id}}, origin.id), "remote survey assigned");
        for (unsigned tick = 0; tick < ticks_per_round; ++tick) {
            controller.tick(world.tick());
            world.step(sim::constants::fixed_time_step,{});
        }
        require(ship.warp_drive.active() && !controller.complete(id) && controller.visited(id).empty(),
            "T09 no work effect at a service waypoint");
        for (unsigned i = 0; i < 12'000 && !controller.complete(id); ++i) {
            controller.tick(world.tick());
            world.step(sim::constants::fixed_time_step,{});
        }
        require(controller.complete(id) && controller.visited(id) == std::vector{target.id},
            "T09 actual arrival and survey at the chosen destination");
    }
}

void overlap_and_approach() {
    {
        auto world = fixtures::network_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(world);
        const auto id = world.spacecrafts().at(1).id;
        auto& ship = *sim::WorldGeometryFixture::find_ship_for_setup(world, id);
        if (ship.docked()) world.try_toggle_docking_for_ship(id);
        const auto& local = named(world, "Source: beacon 1");
        // Только подготовка теста: два реально разных адреса в одной области действия.
        const auto& target = named(world, "Via: beacon 1");
        sim::WorldGeometryFixture::set_beacon_position(world, target.id, local.body.position + sim::Vec2{100, 0});
        put_at(ship, local);
        sim::AgentSimulation controller(world);
        require(controller.assign(id, {1, agents::Role::Scout, 0, {target.id}}, local.id), "overlap fixture");
        controller.tick(0);
        require(controller.complete(id) && controller.visited(id) == std::vector{target.id},
            "T06 closer beacon must not replace the chosen target");
        const auto other_id = world.spacecrafts().at(2).id;
        auto& other = *sim::WorldGeometryFixture::find_ship_for_setup(world, other_id);
        if (other.docked()) world.try_toggle_docking_for_ship(other_id);
        const auto& remote = world.universe().galaxies.back().star_systems.back();
        other.current_system_id = remote.id;
        put_at(other, target);
        require(controller.assign(other_id, {2, agents::Role::Scout, 0, {target.id}}, target.id), "remote fixture");
        controller.tick(1);
        require(!controller.complete(other_id), "T06 same coordinates in another system are not presence");
        require(!remote.navigation_beacons.empty(), "remote service fixture");
        const auto station = fixtures::require_home_station(world).id;
        require(!controller.add_service({station, remote.navigation_beacons.front().id, 1, 0}) &&
            controller.add_service({station, local.id, 1, 0}) &&
            !controller.add_service({station, target.id, 1, 0}), "T08 invalid and conflicting service registration");
    }
    for (bool powered : {false,true}) {
        auto world = fixtures::port_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(world);
        const auto id = world.spacecrafts().at(1).id;
        auto& ship = *sim::WorldGeometryFixture::find_ship_for_setup(world, id);
        if (ship.docked()) world.try_toggle_docking_for_ship(id);
        const auto& point = named(world, "Hub: beacon 1");
        put_at(ship, point, {point.activation_radius + 5.0, 0});
        if (!powered) ship.set_fuel(5);
        auto initial_fuel = ship.fuel_mass;
        const auto initial_position = ship.body.position;
        sim::AgentSimulation controller(world);
        require(controller.assign(id, {3, agents::Role::Scout, 0, {point.id}}, point.id), "physical approach fixture");
        for (unsigned tick = 0; tick < (powered ? 1200U : 30U) && !controller.complete(id); ++tick) {
            controller.tick(world.tick());
            require(!ship.warp_drive.active(), "T08 no self jump to the same point");
            if (tick == 0) require(!controller.complete(id) && (ship.body.position - initial_position).length() == 0.0,
                "T08 no immediate teleport or visit");
            world.step(sim::constants::fixed_time_step,{});
        }
        require(controller.complete(id) == powered, "T08 physical approach needs resources");
        if (powered) require(ship.fuel_mass < initial_fuel, "T08 actual physical thrust fuel");
    }
}

void navigation_budget_can_recover() {
    const auto run = [](bool use_a_star) {
        auto world = fixtures::port_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(world);
        worldgen::World catalog;
        for (unsigned id = 1; id <= 42; ++id) {
            catalog.systems.push_back({{id, {double(id), 0}}, 1, "Budget", false});
            if (id > 1) catalog.connections.push_back({id - 1, id, 1, true});
        }
        const auto nodes = world.install_generated_region(catalog);
        auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
        if (ship.docked()) world.try_toggle_docking();
        const auto& start = *world.find_beacon(nodes.front().beacon_id);
        ship.current_system_id = nodes.front().system_id;
        put_at(ship, start);
        const auto initial_revision = world.route_graph().revision();
        const auto initial_resources = travel::Resources{ship.fuel_mass, ship.warp_energy_j};
        sim::AgentSimulation controller(world);
        require(controller.assign(ship.id, {42, agents::Role::Scout, 0,
            {nodes.back().beacon_id}, std::nullopt, use_a_star}, start.id), "T12 larger plan fixture");
        controller.tick(0);
        require(controller.inspection(ship.id)->last_plan == search::SearchStatus::BudgetExceeded &&
            !ship.warp_drive.active(), "T12 initial limit rejects without committing anything");
        world.step(sim::constants::fixed_time_step,{});
        controller.tick(world.tick());
        require(controller.inspection(ship.id)->last_plan == search::SearchStatus::Found &&
            ship.warp_drive.active() && world.route_graph().revision() == initial_revision &&
            ship.fuel_mass == initial_resources.fuel_kg && ship.warp_energy_j == initial_resources.energy_j,
            "T12 increased budget can use the found route without an external revision or debit");
        const auto& route = ship.warp_drive.execution.route;
        require(!route.legs.empty(), "T11 tangible segment");
        return std::pair{route.legs.front().edge, route.legs.front().quote.cost};
    };
    require(run(false) == run(true), "T11 Dijkstra and A* agree on the concrete first segment");
}

void approach_handoff() {
    auto world = fixtures::port_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    if (ship.docked()) world.try_toggle_docking();
    const auto& beacon = world.active_star_system().navigation_beacons.front();
    ship.body.position = ship.previous_position = beacon.body.position + sim::Vec2{beacon.activation_radius + 5, 0};
    ship.body.velocity = beacon.body.velocity;
    sim::AgentSimulation controller(world);
    require(controller.assign(ship.id, {19, agents::Role::Scout, 0, {beacon.id}}, beacon.id), "assign bounded approach");
    const auto step = [&] {
        controller.tick(world.tick());
        world.step(sim::constants::fixed_time_step, {});
    };
    const auto before = ship.fuel_mass;
    step();
    require(ship.fuel_mass < before && !controller.complete(ship.id), "accepted physical steering before handoff");
    const auto prior = controller.inspect(ship.id)->permit;
    const auto fuel = ship.fuel_mass;
    require(controller.request_control(ship.id, agents::Controller::Player), "take control during approach");
    for (unsigned i = 0; i<10; ++i) step();
    require(ship.fuel_mass == fuel && !ship.warp_drive.active() && !controller.complete(ship.id) &&
        controller.inspect(ship.id)->permit.epoch == prior.epoch + 1, "stale steering never executes in the player epoch");
    require(controller.request_control(ship.id, agents::Controller::Agent), "return from player");
    for (unsigned i = 0; i<1200 && !controller.complete(ship.id); ++i) step();
    require(ship.fuel_mass < fuel && controller.complete(ship.id), "approach resumes under current owner");
}

void service_handoff() {
    auto world = fixtures::port_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    require(ship.docking.has_value(), "initial physical dock");
    const auto station = ship.docking->station_id;
    const auto beacon = world.active_star_system().navigation_beacons.front().id;
    ship.set_fuel(10);
    sim::AgentSimulation controller(world);
    require(controller.assign(ship.id, {1, agents::Role::Cargo, beacon, {beacon}}, beacon), "assign");
    require(controller.add_service({station, beacon, 40, 0}), "register partial refuel");
    const auto step = [&] {
        controller.tick(world.tick());
        world.step(sim::constants::fixed_time_step, {});
    };
    for (unsigned i = 0; i<10 && controller.inspection(ship.id)->action != agents::ActionKind::Refuel; ++i) step();
    require(controller.inspection(ship.id)->action == agents::ActionKind::Refuel && ship.fuel_mass == 10,
        "Refuel accepted but not committed");
    const auto original = controller.inspect(ship.id)->permit;
    require(controller.request_control(ship.id, agents::Controller::Player) &&
          controller.inspect(ship.id)->permit == original, "handoff is deferred");
    step();
    const auto current = controller.inspect(ship.id)->permit;
    require(current.owner == agents::Controller::Player && current.epoch == original.epoch + 1, "single epoch boundary");
    for (unsigned i = 0; i<10 && ship.fuel_mass < 50; ++i) step();
    require(ship.fuel_mass == 50 && !controller.complete(ship.id), "accepted service completed once while player owns ship; no cargo effect");
    for (unsigned i = 0; i<10; ++i) step();
    require(ship.fuel_mass == 50 && controller.inspect(ship.id)->permit == current, "no duplicate service or authority");
    require(controller.request_control(ship.id, agents::Controller::Agent), "reassign controller");
    for (unsigned i = 0; i<30 && !controller.complete(ship.id); ++i) step();
    require(ship.fuel_mass == 50 && controller.complete(ship.id) &&
        controller.inspect(ship.id)->permit.epoch == current.epoch + 1, "agent resumes normal cargo work without second fuel transfer");
}

void optional_midpoint_service_does_not_consume_the_cargo_plan() {
    auto world = fixtures::port_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    const auto id = world.spacecrafts().at(1).id;
    auto& ship = *sim::WorldGeometryFixture::find_ship_for_setup(world, id);
    if (ship.docked()) world.try_toggle_docking_for_ship(id);
    const auto& pickup = named(world, "Source: beacon 1");
    const auto& service = named(world, "Via: beacon 1");
    const auto& destination = named(world, "Hub: beacon 1");
    ship.set_fuel(ship.maximum_fuel_mass - 1);
    put_at(ship, pickup);
    sim::AgentSimulation controller(world);
    require(controller.add_service({fixtures::require_home_station(world).id, service.id, 40, 10}),
        "T10 registered optional service on a different waypoint");
    require(controller.assign(id, {66, agents::Role::Cargo, pickup.id, {destination.id}}, pickup.id),
        "T10 ordinary cargo task");
    for (unsigned i = 0; i < 12'000 && !controller.complete(id); ++i) {
        controller.tick(world.tick());
        world.step(sim::constants::fixed_time_step, {});
    }
    require(controller.complete(id) && controller.visited(id) == std::vector{destination.id},
        "T10 ordinary cargo delivery must proceed with optional service and unchanged runtime limits");
}

void reject_stale_session() {
    auto world = fixtures::port_simulation(871);
    const auto id = world.active_spacecraft_id_value();
    auto beacon = named(world, "Source: beacon 1").id;
    sim::AgentSimulation stale(world,{24,true,true});
    require(stale.assign(id, {4, agents::Role::Scout, 0, {beacon}}, beacon), "old controller fixture");
    auto old_permit = stale.inspect(id)->permit;
    fixtures::reset_port_world(world, 871);
    require(!stale.inspect(id) && !stale.complete(id), "T42 previous session isn't queryable by recycled identity");
    try {
        stale.tick(world.tick());
        require(false, "old simulation controller must not execute");
    } catch (const std::logic_error&) {}
    sim::AgentSimulation fresh(world,{24,true,true});
    beacon = named(world, "Source: beacon 1").id;
    require(fresh.assign(id, {5, agents::Role::Scout, 0, {beacon}}, beacon), "fresh controller fixture");
    require(fresh.inspect(id)->permit == old_permit && fresh.inspection(id)->task == 5,
        "T42 new facade does not see old planning work");
}

}

static_assert(std::is_same_v<decltype(std::declval<sim::AgentSimulation&>().inspect(1)),
    std::optional<sim::CivilianAgentView>>);

namespace sim {
struct AgentPhaseTestAccess {
static agents::PlannerOutcome plan_work(sim::AgentSimulation& c, agents::AgentRecord& a, unsigned goal) {
    c.apply_events(c.simulation.tick());
    const auto own=c.observe(a,c.simulation.tick());
    require(own.has_value(),"actual observation");
    const auto input=c.evaluate(a,*own);
    require(std::ranges::any_of(input.goals,[&](const auto& g){return g.id==goal&&g.feasible;}),"Utility selected actionable goal");
    a.goal=goal;
    auto p=c.plan(a,*own,*a.goal,128);
    if(p.status!=search::SearchStatus::Found)
        std::cerr<<"plan status="<<int(p.status)<<" expanded="<<p.expanded<<"\n";
    require(p.status==search::SearchStatus::Found,"actual GOAP plan");
    return p;
}
static agents::IssuedAction issue(agents::AgentRecord& a, agents::PlannerOutcome p, agents::ActionKind kind, unsigned id){
    a.plan.reset();
    std::cerr<<"issue expect "<<int(kind)<<":"<<id<<" got";
    for(const auto& step:p.path)std::cerr<<" "<<int(step.kind)<<":"<<step.target;
    std::cerr<<"\n";
    require(!p.path.empty()&&p.path.front().kind==kind&&p.path.front().target==id,"actual first work action and target");
    require(a.plan.replace(std::move(p.path)),"install actual plan");
    return a.plan.issue().value();
}
static void displacement(){
    auto w = fixtures::port_simulation(871); sim::WorldGeometryFixture::clear_asteroids(w);
    const auto id=w.spacecrafts().at(1).id;
    auto& ship=*sim::WorldGeometryFixture::find_ship_for_setup(w, id);
    if(ship.docked()) w.try_toggle_docking_for_ship(id);
    const auto& beacon=named(w,"Source: beacon 1");
    put_at(ship,beacon);
    sim::AgentSimulation c(w);
    require(c.assign(id,{17,agents::Role::Scout,0,{beacon.id}},beacon.id),"T04 assignment");
    auto a = *c.runtime.agents().find(id);
    const auto command=issue(a,plan_work(c,a,100),agents::ActionKind::Survey,beacon.id);
    // Точная фазовая инъекция дрейфа: между настоящими issue и execute.
    put_at(ship,beacon,{beacon.activation_radius+5,0});
    const auto outcome=c.execute({id,a.control.permit(),command});
    require(outcome==agents::ActionOutcome::Rejected&&!c.complete(id)&&c.visited(id).empty(),"T04 no distant effect");
    a.plan.confirm(command.token,*outcome);
    const auto fuel=ship.fuel_mass;
    for(unsigned i=0;i<1400&&!c.complete(id);++i){c.tick(w.tick());w.step(sim::constants::fixed_time_step,{});}
    require(c.visited(id)==std::vector{beacon.id}&&ship.fuel_mass<fuel,"T04 actual thrust and one visit");
    for(unsigned i=0;i<10;++i){c.tick(w.tick());w.step(sim::constants::fixed_time_step,{});}
    require(c.visited(id)==std::vector{beacon.id},"T04 no repeat");
    std::cout<<"T04 PASS actual Survey issue => displacement => refused effect => physical return and one visit\n";
}
};
}

int main() {
    sim::AgentPhaseTestAccess::displacement();
    observation_range();
    observation_and_survey();
    real_presence_and_service_targets();
    exact_work_boundary_and_cargo_phases();
    overlap_and_approach();
    navigation_budget_can_recover();
    approach_handoff();
    service_handoff();
    optional_midpoint_service_does_not_consume_the_cargo_plan();
    reject_stale_session();
}
