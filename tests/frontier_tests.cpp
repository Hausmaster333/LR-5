#include "scenarios/frontier_models.hpp"
#include "support/fleet_setup.hpp"
#include <sim/world/frontier.hpp>
#include "graph_test_support.hpp"
#include "world_geometry_fixture.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using graph_tests::expect;
using graph_tests::expect_throws;

sim::UniversePlan map_plan() {
    sim::UniversePlan plan;
    plan.seed = 120;
    plan.belt_probability = 1;
    plan.galaxies = {{1, "First", {}, {}, 100, 8}, {2, "Second", {}, {}, 200, 1}};
    plan.authored = {{{0, {0, 0}}, 1, "Origin", false}, {{1, {3, 4}}, 1, "Near", false},
                     {{2, {9, 4}}, 1, "Outpost", false}};
    return plan;
}

void check_session_boundary() {
    sim::SettlementPlan settings;
    settings.settlements = 2;
    settings.fleet = 4;
    settings.models = scenarios::frontier_models(8, false);
    sim::Frontier scene(map_plan(), settings);
    auto& world = scene.world();
    expect_throws<std::logic_error>([&] { world.step(sim::constants::fixed_time_step, {}); }, "owned step");
    expect_throws<std::logic_error>([&] { world.reset({}, 123); }, "owned reset");
    expect(!world.tick(), "failed clock operations leave tick unchanged");
    const auto dormant = world.deferred_system_count();
    const auto remote = world.atlas().back().star_systems.front().id;
    expect(world.map_system(remote) && world.map_galaxy_for_system(remote) &&
        world.deferred_system_count() == dormant, "map reads leave orbits asleep");
    expect_throws<std::invalid_argument>([&] {
        world.spawn_model({settings.models.carrier, 0, remote, {}, {}, 0, 0, -1.0});
    }, "negative starting fuel");
    expect(world.deferred_system_count() == dormant, "rejected spawn does not activate orbits");
    sim::Simulation independent(world);
    independent.step(sim::constants::fixed_time_step, {});
    expect(!world.tick() && independent.tick() == 1, "snapshot clock is independent");
    scene.step();
    expect(world.tick() == 1, "session still advances");
}

void check_capabilities_and_authority() {
    sim::SettlementPlan settings;
    settings.settlements = 2;
    settings.fleet = 4;
    settings.models = scenarios::frontier_models(8, false);
    auto& models = settings.models;
    const auto carrier = models.carrier;
    auto catalog = models.catalog->snapshot();
    auto blind = catalog->clone(carrier, "Blind");
    blind.remove<sim::Sensors>();
    models.carrier = catalog->publish(std::move(blind));
    models.catalog = catalog;
    sim::Frontier parked(map_plan(), settings);
    const auto id = parked.outposts().front().ships.front();
    expect(parked.survey(id).empty() && parked.known_deposits(id).empty(), "survey needs a radar");
    settings.start = sim::FleetStart::Autonomous;
    expect_throws<std::invalid_argument>([&] { sim::Frontier invalid(map_plan(), settings); }, "blind mining fleet");
    auto immobile = catalog->clone(carrier, "Immobile");
    immobile.unmount("main");
    models.carrier = catalog->publish(std::move(immobile));
    expect_throws<std::invalid_argument>([&] { sim::Frontier invalid(map_plan(), settings); }, "immobile fleet");

    models.carrier = carrier;
    settings.fleet = 8; // После потерь квота разведки превышает размер оставшегося флота.
    sim::Frontier scene(map_plan(), settings);
    auto& world = scene.world();
    auto& agents = scene.civilians();
    const auto& home = scene.outposts().front();
    const auto& transport = *world.find_spacecraft(home.ships.front());
    const auto position = transport.body.position;
    const auto velocity = transport.body.velocity;
    for (const auto& port : scene.outposts())
        for (auto ship : port.ships) expect(world.remove_model(ship), "remove initial free transport");
    const auto fresh = world.spawn_model({carrier, 0, home.system, position, velocity, 0, 0, {}});
    world.set_ship_faction(fresh, settings.owner);
    agents.configure_strategy(2);
    expect(!agents.can_dispatch(fresh), "foreign player cannot dispatch");
    scene.step();
    const auto* order = agents.delivery_order(1);
    expect(scene.stats().mined && order && order->ship == fresh && order->authority == settings.owner &&
        order->status == sim::DeliveryStatus::Reserved, "independent supply with newly built carrier");
    std::uint64_t last{};
    for (unsigned i = 0; i < 3000; ++i) last = agents.cancel_delivery(1);
    scene.step();
    expect(agents.cancellation_receipt(1) && agents.cancellation_receipt(last) &&
        agents.cancellation_receipt(last)->status ==
        sim::CancellationStatus::Denied, "cancellations survive processing tick");
    scene.step();
    expect(!agents.cancellation_receipt(1) && agents.cancellation_receipt(last), "bounded cancellation history");
    expect(!agents.can_cancel_delivery(1), "foreign player cannot cancel supply");
}

void check_history_lifetime() {
    sim::LogisticsLedger ledger;
    expect(ledger.add(1, 10, 10, 0) && ledger.add(2, 0, 10, 10), "history depots");
    const auto pending = ledger.submit(1, 1, 2, 3, 1);
    const auto reserved = ledger.submit(2, 1, 2, 2, 1);
    const auto loaded = ledger.submit(3, 1, 2, 4, 1);
    expect(ledger.reserve(reserved) && ledger.reserve(loaded) && ledger.load(loaded, 3, 1), "history setup");
    for (unsigned i = 0; i < 5000; ++i) {
        ledger.deny(ledger.submit(4, 1, 2, 1, 1), "rejected");
        ledger.trim_history();
    }
    expect(!ledger.get(4) && ledger.get(5003) && ledger.get(pending) &&
        ledger.abort(reserved) && ledger.deliver(loaded, 3, 2), "only terminal receipts expire");
    expect(ledger.depots().at(2).stock == 4 && !ledger.depots().at(1).reserved_out, "history has no cargo");
}

void check_custom_models() {
    sim::SettlementPlan settings;
    settings.settlements = 2;
    settings.pilot = true;
    settings.fleet = 4;
    settings.models = scenarios::frontier_models(13, true);
    auto& models = settings.models;
    sim::Frontier scene(map_plan(), settings);
    const auto id = scene.outposts().front().ships.at(1);
    expect(scene.world().model_of(id) == models.carrier
        && scene.world().find_spacecraft(id)->cargo_capacity_lots == 13
        && scene.world().model_of(scene.world().active_spacecraft_id_value()) == models.courier, "custom fleet");
    auto catalog = models.catalog->snapshot();
    auto invalid_depot = catalog->clone(models.depot, "Invalid engine");
    invalid_depot.replace<sim::OrbitControlDefinition>(sim::OrbitControlDefinition{1, .01, 1e-6, 0});
    expect_throws<std::invalid_argument>([&] { catalog->publish(std::move(invalid_depot)); },
        "zero specific impulse accepted");
    auto wide = catalog->clone(models.carrier, "Wide");
    wide.replace<sim::Hull>(sim::Hull{"Wide", 400, 180, 200});
    wide.replace<sim::CollisionShape>(std::vector{sim::CircleCollider{{}, 200}});
    models.carrier = catalog->publish(std::move(wide));
    models.catalog = catalog;
    sim::Frontier spaced(map_plan(), settings);
    const auto& workers = spaced.outposts().back().ships;
    expect((spaced.world().find_spacecraft(workers.at(0))->body.position -
            spaced.world().find_spacecraft(workers.at(1))->body.position).length() >= 400,
        "oversized models overlap at spawn");
    auto local = catalog->clone(models.carrier, "Local");
    local.unmount("warp");
    models.carrier = catalog->publish(std::move(local));
    models.catalog = catalog;
    expect_throws<std::invalid_argument>([&] { sim::Frontier bad(map_plan(), settings); }, "carrier lacks warp");
    models.carrier = scenarios::frontier_models(8, false).carrier;
    expect_throws<std::invalid_argument>([&] { sim::Frontier bad(map_plan(), settings); }, "foreign carrier");
}

void check_supply_conflict() {
    auto plan = map_plan();
    plan.galaxies.resize(1);
    plan.authored.resize(2);
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = 2;
    settings.fleet = 4;
    sim::Frontier scene(plan, settings);
    const auto& ships = scene.outposts()[0].ships;
    const auto target = scene.outposts()[1].depot;
    expect(scene.extract(ships[0], scene.survey(ships[0]).at(0), 16), "supply stock");
    expect(scene.stats().mined == 16, "manual mining counted once");
    const auto first = scene.request_supply(ships[0], target);
    const auto second = scene.request_supply(ships[1], target);
    scene.step();
    scene.step();
    auto& agents = scene.civilians();
    const auto& depot = agents.depots().at(target);
    expect(depot.reserved_in + depot.stock == depot.desired &&
        agents.delivery_order(second)->status == sim::DeliveryStatus::Denied, "recheck shortage");
    for (unsigned i = 0; i < 150 * travel::ticks_per_second; ++i) scene.step();
    expect(agents.delivery_order(first)->status == sim::DeliveryStatus::Delivered &&
        depot.stock == depot.desired, "one fulfilled demand");
}

void check_mining_relief() {
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = 3;
    settings.fleet = 3;
    settings.exporters = 1;
    settings.start = sim::FleetStart::Autonomous;
    sim::Frontier scene(map_plan(), settings);
    scene.step();
    const auto* order = scene.civilians().delivery_order(1);
    const auto& home = scene.outposts().front();
    expect(home.exporter && order && order->ship != home.ships.front(), "free hauler before sole miner");
    const auto first = scene.stats().mined;
    for (unsigned i = 0; i < travel::ticks_per_second; ++i) scene.step();
    expect(scene.stats().mined > first, "production continues during pickup");
}

void check_small_fleets() {
    for (unsigned count : {1U, 2U, 18U}) {
        auto plan = map_plan();
        plan.seed = count == 1 ? 124 : count == 2 ? 122 : 120;
        sim::SettlementPlan settings;
        settings.models = scenarios::frontier_models(8, false);
        settings.settlements = 3;
        settings.fleet = count;
        settings.exporters = count == 2 ? 2 : 1;
        settings.start = sim::FleetStart::Autonomous;
        settings.replenishment_seconds = 20;
        sim::Frontier scene(plan, settings);
        const auto& home = scene.outposts().front();
        for (unsigned i = 0; i < 300 * travel::ticks_per_second; ++i) {
            if (count == 18 && i % travel::ticks_per_second == 0)
                scene.civilians().submit_delivery(home.ships.front(), home.depot, scene.outposts()[1].depot, 0);
            scene.step();
        }
        expect(scene.stats().delivered >= 2, "repeat delivery despite small fleet or invalid queue");
    }
}

void check_autonomy() {
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = 3;
    settings.fleet = 18;
    settings.start = sim::FleetStart::Autonomous;
    settings.replenishment_seconds = 20;
    settings.pilot = true;
    settings.models = scenarios::frontier_models(8, true);
    sim::Frontier scene(map_plan(), settings);
    const auto pilot = scene.world().active_spacecraft_id_value();
    expect(pilot && !scene.civilians().can_dispatch(pilot), "pilot excluded");
    expect(scene.stats().active_orders == 0 && scene.world().tick() == 0, "no scripted order");
    expect_throws<std::logic_error>([&] { scene.civilians().tick(0); }, "session owns agent phase");
    scene.step();
    const auto first = scene.stats().mined;
    scene.step();
    expect(first && scene.stats().mined == first, "no repeat before production interval");
    // Несколько полных рейсов с физическим подходом к обоим складам.
    for (unsigned second = 0; second < 300; ++second) {
        for (travel::Tick i = 0; i < travel::ticks_per_second; ++i) scene.step();
        const auto& stats = scene.stats();
        auto balance = stats.in_cargo + stats.consumed + scene.civilians().cargo_lost();
        for (const auto& [beacon, depot] : scene.civilians().depots()) {
            expect(depot.reserved_out <= depot.stock && depot.stock + depot.reserved_in <= depot.capacity,
                   "reservations within stock and capacity");
            expect(!depot.desired || depot.stock + depot.reserved_in <= depot.desired, "no double allocation");
            balance += depot.stock;
        }
        expect(balance == stats.mined, "resource conservation");
    }
    const auto& stats = scene.stats();
    expect(stats.surveyed && stats.delivered > 2 && stats.consumed && stats.mined > 4 * settings.demand,
           "ongoing exploration, production and demand");
    settings.exporters = 4;
    expect_throws<std::invalid_argument>([&] { sim::Frontier invalid(map_plan(), settings); }, "producer count");
}

void check_large_flight_batch() {
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = 2;
    settings.fleet = 10003;
    sim::Frontier scene(map_plan(), settings);
    sim::Simulation world(scene.world());
    for (unsigned tick = 0; tick < 4; ++tick) {
        const auto dt = sim::constants::fixed_time_step;
        std::vector<sim::RigidBody2D> expected;
        expected.reserve(*settings.fleet);
        for (const auto& ship : world.spacecrafts())
            expected.push_back(sim::WorldGeometryFixture::reference_flight(world, ship, dt));
        expect(expected.size() == *settings.fleet, "large batch includes all ships");
        world.step(dt, {});
        std::size_t index = 0;
        for (const auto& ship : world.spacecrafts()) {
            const auto& reference = expected[index++];
            expect(reference.position.x == ship.body.position.x && reference.position.y == ship.body.position.y &&
                reference.velocity.x == ship.body.velocity.x && reference.velocity.y == ship.body.velocity.y,
                "every batch partition agrees with scalar flight");
        }
    }
}

void check_physics_frame() {
    using Fixture = sim::WorldGeometryFixture;
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = 2;
    settings.fleet = 6;
    sim::Frontier scene(map_plan(), settings);
    sim::Simulation world(scene.world());
    const auto& home = scene.outposts().front();
    const auto& star = world.find_star_system(home.system)->celestial_bodies.front();
    for (unsigned step = 0; step < 32; ++step) {
        if (step == 7 || step == 21) world.toggle_gravity_source(home.system, star.id);
        const auto dt = sim::constants::fixed_time_step * (step % 2 ? 0.5 : 1.0);
        std::vector<sim::RigidBody2D> expected;
        for (const auto& port : scene.outposts())
            for (auto id : port.ships)
                expected.push_back(Fixture::reference_flight(world, *world.find_spacecraft(id), dt));
        world.step(dt, {});
        std::size_t index = 0;
        for (const auto& port : scene.outposts()) {
            for (auto id : port.ships) {
                const auto& body = world.find_spacecraft(id)->body;
                const auto& reference = expected[index++];
                expect((body.position - reference.position).length() < 1e-8 &&
                    (body.velocity - reference.velocity).length() < 1e-10, "gravity frame agrees with scalar Verlet");
            }
        }
    }

    // Обе границы снаружи звезды. Проверка только конечной точки пропустила бы удар.
    auto& ship = *Fixture::find_ship_for_setup(world, home.ships.front());
    ship.previous_position = star.previous_position - sim::Vec2{2 * star.radius, 0};
    ship.body.position = star.body.position + sim::Vec2{2 * star.radius, 0};
    Fixture::resolve_contacts(world);
    expect(!ship.alive(), "swept path through star is retained");

    auto& other = *Fixture::find_ship_for_setup(world, home.ships.back());
    const auto& station = Fixture::station_for_setup(world, home.station);
    const auto center = station.world_point(station.colliders.front().local_center);
    other.body.angle = 0;
    other.colliders = {{{10000, 0}, 100}};
    other.body.position = other.previous_position = center - sim::Vec2{10000, 0};
    const auto before = other.body.position;
    Fixture::resolve_contacts(world);
    expect((other.body.position - before).length() > 0, "offset collider reaches station outside hull radius");
}

void check_idle_scout() {
    for (bool sleep : {false, true}) {
        sim::SettlementPlan settings;
        settings.models = scenarios::frontier_models(8, false);
        settings.fleet = 1;
        settings.idle_scout_sleep = sleep;
        sim::Frontier scene(map_plan(), settings);
        const auto& home = scene.outposts().front();
        const auto id = home.ships.front();
        auto& controller = scene.civilians();
        sim::CivilianTask task{};
        task.id = id;
        task.role = agents::Role::Scout;
        task.local_charts = true;
        task.objectives = {home.beacon};
        expect(controller.assign(id, task, home.beacon), "local survey");
        for (int i = 0; i < 240; ++i) scene.step();
        expect(controller.complete(id) && !controller.inspect(id)->goal, "idle after survey");
        const auto prior = controller.stats().selected;
        for (int i = 0; i < 120; ++i) scene.step();
        expect(controller.stats().selected - prior == (sleep ? 1U : 5U), "idle cadence");
        if (!sleep) continue;

        // Сразу после планового опроса до следующего остаётся почти секунда.
        const auto after_poll = [&] {
            const auto before = controller.stats().selected;
            for (int i = 0; i < 120 && controller.stats().selected == before; ++i) scene.step();
            expect(controller.stats().selected == before + 1, "periodic poll");
            scene.step();
            expect(controller.stats().selected == before + 1, "no polling on next tick");
            return before + 1;
        };
        auto selected = after_poll();
        const auto decisions = controller.stats().detailed + controller.stats().aggregate;
        sim::WorldGeometryFixture::damage(scene.world(), id, 1);
        scene.step();
        expect(controller.stats().selected == selected + 1 &&
            controller.stats().detailed + controller.stats().aggregate == decisions + 1,
            "damage wakes scout and runs decision phase");

        selected = after_poll();
        ++task.id;
        expect(controller.assign(id, task, home.beacon), "replace completed task");
        scene.step();
        expect(controller.stats().selected == selected + 1, "new task wakes scout");
        for (int i = 0; i < 240; ++i) scene.step();
        expect(controller.complete(id), "replacement survey completed");
        selected = after_poll();
        expect(controller.request_control(id, agents::Controller::Player), "request control");
        scene.step();
        expect(controller.stats().selected == selected + 1 &&
            controller.inspect(id)->permit.owner == agents::Controller::Player, "handoff wakes scout");
    }
}

void check_sparse_chart() {
    sim::NavigationNetwork routes;
    for (unsigned i = 1; i <= 4; ++i) routes.add_node({i, i});
    for (unsigned i = 1; i <= 3; ++i) {
        sim::RouteEdge edge;
        edge.from_node_id = i;
        edge.to_node_id = i + 1;
        routes.add_edge(edge);
    }
    const graph::EdgeId first{0}, missing{1}, last{2};
    const std::vector ids{last, first, last};
    auto chart = routes.subset(ids);
    expect(chart.edges().size() == 2 && !chart.find_edge(missing) &&
        chart.outgoing_edges(3).front() == last, "sparse chart keeps original IDs");
    expect(!chart.set_edge_status(missing, false, false) &&
        chart.set_edge_snapshot(last, true, true, 3) && chart.set_edge_status(last, false, true) &&
        chart.find_edge(last)->risk == 3 && !chart.find_edge(last)->available &&
        routes.find_edge(last)->available && chart.find_edge(first)->available, "local policy isolation");
}

void check_orbits() {
    auto built = sim::build_universe(map_plan());
    auto& remote = built.definition.universe.galaxies.back().star_systems.back();
    sim::NavigationBeacon marker;
    marker.id = 900001;
    marker.name = "Remote";
    marker.parent_body_id = remote.celestial_bodies.front().id;
    marker.orbit.semi_major_axis = 5 * remote.celestial_bodies.front().radius;
    marker.activation_radius = 5000;
    marker.safe_exit_radius = 2000;
    remote.navigation_beacons.push_back(marker);
    const auto remote_id = remote.id;
    auto direct = built.definition;
    direct.defer_unobserved_orbits = false;
    sim::Simulation world(std::move(built.definition));
    sim::Simulation reference(std::move(direct));
    expect(world.map_beacon(marker.id) && world.map_beacon(marker.id)->name == marker.name &&
        world.map_system_for_beacon(marker.id) == world.map_system(remote_id) &&
        world.map_galaxy_for_beacon(marker.id) == world.map_galaxy_for_system(remote_id),
        "remote beacon metadata");
    expect(world.deferred_system_count() == 11, "only observer awake");
    const auto id = built.origins.at(2).system_id;
    for (double seconds : {1.0, 75.0, 35000.0}) {
        world.step(seconds, {});
        reference.step(seconds, {});
    }
    const auto* system = world.find_star_system(id);
    expect(world.deferred_system_count() == 10, "single wake");
    for (double seconds : {0.0, 5.0, 123.0}) {
        world.step(seconds, {});
        reference.step(seconds, {});
        for (const auto& body : system->celestial_bodies) {
            const auto* other = sim::find_celestial_body(*reference.find_star_system(id), body.id);
            expect(other && (body.body.position - other->body.position).length() < 1e-6 &&
                (body.previous_position - other->previous_position).length() < 1e-6 &&
                (body.body.velocity - other->body.velocity).length() < 1e-9, "live orbit boundaries");
        }
    }
    sim::Simulation copy(world);
    copy.universe();
    expect(copy.deferred_system_count() == 0 && world.deferred_system_count() == 10, "independent reads");
    const auto* actual = world.find_beacon(marker.id);
    const auto* expected = reference.find_beacon(marker.id);
    expect(actual && expected && world.deferred_system_count() == 9 &&
        (actual->body.position - expected->body.position).length() < 1e-6 &&
        (actual->previous_position - expected->previous_position).length() < 1e-6 &&
        (actual->body.velocity - expected->body.velocity).length() < 1e-9, "live beacon boundaries");
}

void check_expedition() {
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    sim::Frontier scene(map_plan(), settings);
    auto& world = scene.world();
    const auto source = scene.outposts().front().system;
    const auto ship = scene.outposts().front().ships.at(0);
    const auto target = scene.origins().at(1).system_id;
    const auto other = scene.origins().at(200).system_id;
    const auto candidates = world.nearby_systems(source, 5);
    const auto reference = sim::build_universe(map_plan());
    for (double radius : {0.0, 4.99, 5.0, 450.0, 2000.0}) {
        std::vector<std::uint32_t> expected;
        for (const auto& system : reference.definition.universe.galaxies.front().star_systems) {
            if (system.id != source && system.interstellar_position_ly.length() <= radius)
                expected.push_back(system.id);
        }
        expect(world.nearby_systems(source, radius) == expected, "index agrees with full scan");
    }
    expect(!world.start_expedition(ship, target, {}, {5, 5, 1}).success, "reject exit inside star");
    expect(candidates.size() == 1 && candidates.front() == target, "inclusive radius");
    expect(!world.start_expedition(ship, other, {1e10, 0}, {1e6, 5, 1}).success, "no cross-galaxy");
    expect(!world.start_expedition(ship, target, {1e10, 0}, {4, 5, 1}).success, "out of range");
    expect(!world.start_expedition(ship, target, {1e10, 0}, {5, 5, 1e12}).success, "energy limit");
    const auto* actor = world.find_spacecraft(ship);
    const auto energy = actor->warp_energy_j;
    expect(world.start_expedition(ship, target, {1e10, 0}, {5, 5, 200}).success, "start expedition");
    bool in_transit = false;
    for (int i = 0; i < 2500 && actor->warp_drive.active(); ++i) {
        scene.step();
        if (!actor->physically_present()) {
            in_transit = true;
            expect(scene.survey(ship).empty(), "no survey in transit");
        }
    }
    expect(in_transit && actor->current_system_id == target && actor->warp_energy_j == energy - 1000 &&
        !actor->warp_drive.active() && world.find_star_system(target)->navigation_beacons.empty(),
        "arrival without infrastructure and single debit");
    expect(!scene.survey(ship).empty(), "survey frontier");
}

void check_shared_exit() {
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.fleet = 2;
    sim::Frontier scene(map_plan(), settings);
    auto& world = scene.world();
    const auto target = scene.origins().at(1).system_id;
    const auto& ships = scene.outposts().front().ships;
    const auto* first = world.find_spacecraft(ships[0]);
    const auto* second = world.find_spacecraft(ships[1]);
    const auto energy = first->warp_energy_j;
    for (auto ship : ships)
        expect(world.start_expedition(ship, target, {1e10, 0}, {5, 5, 200}).success, "paired departure");
    for (int i = 0; i < 2500 && first->current_system_id != target && second->current_system_id != target; ++i)
        scene.step();
    expect(first->physically_present() != second->physically_present(), "one ship waits for occupied exit");
    for (int i = 0; i < 10; ++i) scene.step();
    expect(first->warp_energy_j == energy - 1000 && second->warp_energy_j == energy - 1000,
        "arrival retries do not consume energy");
}

void check_settlements() {
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.reach_ly = 5;
    sim::Frontier young(map_plan(), settings);
    settings.settlements = 2;
    sim::Frontier developed(map_plan(), settings);
    const auto home = young.outposts().front().system;
    const auto remote = developed.origins().at(1).system_id;
    expect(young.world().find_star_system(remote)->navigation_beacons.empty() &&
        developed.outposts().back().system == remote, "development changes infrastructure");
    const auto scout = young.outposts().front().ships.at(0);
    const auto other = developed.outposts().front().ships.at(0);
    const auto known = young.survey(scout);
    expect(known == developed.survey(other), "stable sites across settlement plans");
    for (auto id : known) {
        const auto lhs = young.observation(scout, id).value();
        const auto rhs = developed.observation(other, id).value();
        expect(lhs.system == home && rhs.system == home && lhs.parent == rhs.parent &&
            lhs.remaining == rhs.remaining && lhs.mineral == rhs.mineral &&
            (lhs.local_position - rhs.local_position).length() == 0, "stable resource stream");
    }
    settings.isolated_keys.insert(1);
    expect_throws<std::invalid_argument>([&] { sim::Frontier invalid(map_plan(), settings); },
        "no implicit connection across isolated system");
    settings.reach_ly = 10;
    sim::Frontier isolated(map_plan(), settings);
    expect(isolated.outposts().back().system == isolated.origins().at(2).system_id &&
        isolated.world().find_star_system(remote)->navigation_beacons.empty(), "isolated system untouched");
}

void check_conditions() {
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = 2;
    settings.reach_ly = 5;
    sim::Frontier scene(map_plan(), settings);
    auto& world = scene.world();
    const auto& graph = world.route_graph();
    const auto& forward = graph.edges().front();
    const auto& reverse = graph.edges().back();
    const auto rev = graph.revision();
    expect(!world.set_warp_conditions(forward.id, {1, std::numeric_limits<double>::quiet_NaN()})
        && graph.revision() == rev, "invalid weather leaves graph unchanged");
    const auto actor = scene.outposts().front().ships.at(0);
    expect(world.set_gate_integrity(forward.departure_gate_id, 0.5) &&
        world.set_warp_conditions(forward.id, {0.75, 0.5}) &&
        world.edge_risk_for_ship(actor, forward) == forward.risk + 1.25 &&
        world.edge_risk_for_ship(actor, reverse) == reverse.risk + 0.5, "shared integrity, directional storm");
    const auto planned = world.preview_known_routes_for_ship(actor, scene.outposts().front().beacon,
        scene.outposts().back().beacon, world.live_navigation_for_ship(actor), {100000, 1e9}, sim::RouteCostMode::Fast, {});
    expect(!planned.routes.empty() && planned.routes.front().legs.front().quote.metrics.hazard == world.edge_risk_for_ship(actor, forward),
        "planner sees actual conditions once");
    const auto* carrier = world.find_spacecraft(actor);
    const auto initial = carrier->warp_energy_j;
    expect(world.start_warp_route_for_ship(actor, planned.routes.front(), false).success, "launch before outage");
    expect(world.set_gate_integrity(forward.departure_gate_id, 0) && !world.passage_open(reverse) && !world.passage_open(forward),
        "broken gate stops both directions");
    expect(world.set_warp_edge_status(reverse.id, true, true) && !world.passage_open(reverse),
        "permission does not repair hardware");
    for (int i = 0; i < 3000 && carrier->warp_drive.active(); ++i) scene.step();
    expect(carrier->warp_drive.execution.issue == sim::WarpIssue::GateClosed && carrier->warp_energy_j == initial &&
        !carrier->warp_drive.transit_id(), "failure before admission prevents debit");
    expect(world.set_gate_integrity(forward.departure_gate_id, 1) && world.passage_open(reverse), "repair gate");

    settings.build_gates = false;
    sim::Frontier corridor(map_plan(), settings);
    const auto corridor_id = fleet_setup::delivery(corridor, settings.demand);
    const auto& route = corridor.world().route_graph().edges().front();
    expect(!route.departure_gate_id && route.type == sim::RouteEdgeType::Interstellar &&
        !corridor.world().set_gate_integrity(route.departure_gate_id, 0.5), "corridor has no gate");
    const auto* order = corridor.civilians().delivery_order(corridor_id);
    for (travel::Tick i = 0; i < 120 * travel::ticks_per_second && order->status != sim::DeliveryStatus::Delivered; ++i) corridor.step();
    expect(order->status == sim::DeliveryStatus::Delivered, "interstellar delivery without gates");
}

void check_start_modes() {
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = 2;
    settings.fleet = 2;
    settings.reach_ly = 5;
    sim::Frontier closed(map_plan(), settings);
    const auto closed_id = fleet_setup::delivery(closed, settings.demand);
    const auto& edge = closed.world().route_graph().edges().front();
    expect(closed.world().set_warp_edge_status(edge.id, false, false), "close only outgoing gate");
    closed.step();
    const auto& source = closed.civilians().depots().at(closed.outposts().front().depot);
    expect(closed.civilians().delivery_order(closed_id)->status == sim::DeliveryStatus::Denied
        && source.stock == 8 && source.reserved_out == 0, "no reservation for impossible delivery");
    sim::Frontier moving(map_plan(), settings);
    const auto moving_id = fleet_setup::delivery(moving, settings.demand, true);
    const auto& port = moving.outposts().front();
    const auto* actor = moving.world().find_spacecraft(port.ships.front());
    const auto* order = moving.civilians().delivery_order(moving_id);
    expect(!actor->physically_present() && order->status == sim::DeliveryStatus::InCargo,
        "warm start after loading");
    for (travel::Tick i = 0; i < 120 * travel::ticks_per_second && order->status != sim::DeliveryStatus::Delivered; ++i) moving.step();
    expect(order->status == sim::DeliveryStatus::Delivered &&
        moving.civilians().depots().at(moving.outposts().back().depot).stock == 8, "warm delivery");
    sim::Frontier active(map_plan(), settings);
    fleet_setup::survey(active);
    for (const auto& base : active.outposts())
        expect(active.civilians().inspect(base.ships.front()).has_value(), "scout assigned");
    const auto scout = active.outposts().front().ships.front();
    for (int i = 0; i < 6000 && !active.civilians().complete(scout); ++i) active.step();
    expect(active.civilians().complete(scout), "local map scout finishes survey");
    auto discovered = active.known_deposits(scout);
    expect(!discovered.empty(), "survey found resources");
}

void check_delivery() {
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = 2;
    settings.fleet = 2;
    settings.controller = 2;
    settings.reach_ly = 5;
    sim::Frontier scene(map_plan(), settings);
    const auto& home = scene.outposts().front();
    const auto& destination = scene.outposts().back();
    const auto ship = home.ships.at(0);
    expect(scene.world().system_controller(home.system) == 2 && home.owner == 1, "separate control");
    const auto deposits = scene.survey(ship);
    const auto id = deposits.at(0);
    const auto before = scene.observation(ship, id).value();
    for (auto count : {1U, 7U, 101U}) {
        std::uint64_t total = 0;
        for (unsigned i = 0; i < count; ++i) total += before.sector_stock(i, count);
        expect(total == before.remaining, "no rounding loss during detail change");
    }
    expect_throws<std::out_of_range>([&] { before.sector_stock(0, 0); }, "empty subdivision");
    expect(!scene.observation(destination.ships.at(0), id), "private survey");
    expect(!scene.extract(ship, id, before.remaining + 1), "no overdraft");
    expect(scene.extract(ship, id, 8), "production");
    scene.survey(ship);
    expect(scene.observation(ship, id)->remaining == before.remaining - 8, "resurvey conserves stock");
    const auto order = scene.request_supply(ship, destination.depot);
    auto& agents = scene.civilians();
    bool loaded = false;
    for (unsigned i = 0; i < 120 * travel::ticks_per_second; ++i) {
        scene.step();
        const auto* current = agents.delivery_order(order);
        if (current->status == sim::DeliveryStatus::Denied) throw std::runtime_error(current->reason);
        if (current->status == sim::DeliveryStatus::InCargo) loaded = true;
        if (current->status == sim::DeliveryStatus::Delivered) break;
    }
    expect(loaded && agents.delivery_order(order)->status == sim::DeliveryStatus::Delivered, "delivery complete");
    for (int i = 0; i < 8; ++i) scene.step();
    expect(agents.depots().at(home.depot).stock == 0 && agents.depots().at(destination.depot).stock == 8
        && agents.depots().at(destination.depot).reserved_in == 0, "single delivery");
    settings.isolated_keys.insert(1);
    expect_throws<std::invalid_argument>([&] { sim::Frontier impossible(map_plan(), settings); }, "isolation");
}

} // namespace

int main() {
    return graph_tests::run([] {
        check_mining_relief();
        check_small_fleets();
        check_capabilities_and_authority();
        check_history_lifetime();
        check_session_boundary();
        check_custom_models();
        check_supply_conflict();
        check_autonomy();
        check_large_flight_batch();
        check_physics_frame();
        check_idle_scout();
        check_sparse_chart();
        check_orbits();
        check_expedition();
        check_shared_exit();
        check_delivery();
        check_settlements();
        check_conditions();
        check_start_modes();
    });
}
