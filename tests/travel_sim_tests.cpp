#include "world_geometry_fixture.hpp"
#include "scenarios/lr5.hpp"
#include <iostream>
#include "gate_fixture.hpp"
#include "sim/simulation.hpp"
#include "worldgen/world.hpp"

#include "graph_test_support.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

struct SimulationTravelTestAccess {
    static void replay(sim::Simulation& world, std::uint32_t ship, std::uint64_t token) {
        world.scheduler.schedule(world.tick(), world.tick() + 1, sim::ScheduledKind::TransitExit, ship, token);
    }
    static bool exit_clear(const sim::Simulation& world, const sim::SpacecraftRead& ship,
        const sim::WorldSystem& scene, sim::Vec2 point) {
        return world.warp_exit_clear(ship, scene, point, ship.body.angle);
    }
    static void resolve(sim::Simulation& world) { world.resolve_spacecraft_station_collisions(); }
};

namespace {

void rejected_reset_keeps_accepted_transit() {
    using graph_tests::expect;
    GateFixture fixture;
    auto& world = fixture.world;
    const auto ship_id = fixture.add(0);
    expect(world.start_warp_route_for_ship(ship_id, fixture.route(ship_id, 0, 1)).success,
        "X03 realistic transit accepted");
    for (unsigned i = 0; i < 2000 &&
        sim::WorldGeometryFixture::find_ship_for_setup(world, ship_id)->warp_drive.execution.state != sim::WarpState::Transit; ++i) {
        fixture.step();
    }
    const auto* traveler = world.find_spacecraft(ship_id);
    expect(traveler->warp_drive.execution.state == sim::WarpState::Transit, "X03 starts from a real accepted transit");
    world.step(sim::constants::fixed_time_step / 2.0,{});
    const auto generation = world.session_generation();
    const auto token = traveler->warp_drive.transit_id();
    const auto charged = traveler->warp_energy_j;
    const auto before = world.tick();
    const auto epoch = world.time();
    sim::Simulation control(world);
    auto malformed = scenarios::make_lr5();
    sim::Spacecraft unpublished;
    unpublished.id = 9000;
    unpublished.current_system_id = scenarios::lr5_solar_system;
    unpublished.warp_drive.state = sim::WarpState::Transit;
    unpublished.warp_drive.transit_id = 7;
    malformed.spacecraft.push_back(std::move(unpublished));
    bool refused = false;
    try {
        world.reset(std::move(malformed), 99);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    expect(refused && world.tick() == before && world.time() == epoch &&
        world.session_generation() == generation && world.find_spacecraft(ship_id)->warp_drive.transit_id() == token,
        "X03 reset refuses before publishing over an accepted transit and fractional time");
    for (unsigned i = 0; i < 2000 &&
        sim::WorldGeometryFixture::find_ship_for_setup(world, ship_id)->warp_drive.execution.state == sim::WarpState::Transit; ++i) {
        fixture.step();
        control.step(sim::constants::fixed_time_step,{});
    }
    const auto* actual = world.find_spacecraft(ship_id);
    const auto* expected = control.find_spacecraft(ship_id);
    expect(actual && expected && actual->physically_present() && actual->warp_energy_j == charged &&
        actual->current_system_id == expected->current_system_id &&
        (actual->body.position - expected->body.position).length() == 0.0 && world.tick() == control.tick(),
        "X03 pending arrival, admitted charge and pose survive failed reset");
    const auto zone = fixture.systems[1].system_id;
    expect(world.add_civilian_coaster(zone, 2.5e9, 0.4) == control.add_civilian_coaster(zone, 2.5e9, 0.4),
        "X03 next identity is not spent by the failed load");
    world.reset(scenarios::make_lr5(), 99);
    expect(world.session_generation() == generation + 1 && world.tick() == 0,
        "X03 next valid reset publishes exactly once");
}

void parallel_gate_two_directions() {
    using graph_tests::expect;
    GateFixture fixture;
    auto& world = fixture.world;
    const auto owner = fixture.add(0, 0.0);
    const auto first = fixture.add(0, 0.0001);
    const auto reverse = fixture.add(1, 0.0);
    const auto forward = fixture.route(owner, 0, 1);
    const auto backward = fixture.route(reverse, 1, 0);
    const auto gate = world.route_graph().find_edge(forward.legs.front().edge)->departure_gate_id;
    expect(gate && gate == world.route_graph().find_edge(backward.legs.front().edge)->arrival_gate_id, "T16 same terminal on return");
    expect(world.start_warp_route_for_ship(owner, forward, false).success &&
           world.start_warp_route_for_ship(first, forward, false).success &&
           world.start_warp_route_for_ship(reverse, backward, false).success, "T16 submit three ordered requests");
    auto* a = sim::WorldGeometryFixture::find_ship_for_setup(world, owner);
    auto* b = sim::WorldGeometryFixture::find_ship_for_setup(world, first);
    auto* c = sim::WorldGeometryFixture::find_ship_for_setup(world, reverse);
    for (unsigned i = 0; i != 2000 && a->warp_drive.execution.state != sim::WarpState::Transit; ++i) fixture.step();
    expect(a->warp_drive.transit_id() && b->warp_drive.transit_id() && c->warp_drive.transit_id() &&
           a->warp_drive.execution.admitted_tick == b->warp_drive.execution.admitted_tick &&
           a->warp_drive.execution.admitted_tick == c->warp_drive.execution.admitted_tick,
           "T16 parallel entry in both directions");
    const auto acquired_charge = c->warp_energy_j;
    expect(world.set_warp_edge_status(backward.legs.front().edge, false, false), "T16 revoke after admission");
    for (unsigned i = 0; i != 2000 && c->warp_drive.execution.state == sim::WarpState::Transit; ++i) fixture.step();
    expect(c->warp_drive.execution.current_route_index == 1 && c->warp_energy_j == acquired_charge, "T16 revocation cannot cancel committed reverse arrival");
}

void fleet_arrival() {
    using graph_tests::expect;
    GateFixture fixture;
    auto& world = fixture.world;
    std::vector<std::uint32_t> ships;
    for (unsigned i = 0; i < 64; ++i) ships.push_back(fixture.add(0, i * 0.00001));
    const auto route = fixture.route(ships.front(), 0, 1);
    for (auto id : ships)
        expect(world.start_warp_route_for_ship(id, route).success, "fleet starts together");
    for (unsigned i = 0; i < 2000 &&
        world.find_spacecraft(ships.front())->current_system_id != fixture.systems[1].system_id; ++i)
        fixture.step();
    const auto& scene = *world.find_star_system(fixture.systems[1].system_id);
    for (auto id : ships) {
        const auto& actor = *world.find_spacecraft(id);
        expect(actor.physically_present_in(scene.id) && actor.warp_drive.execution.state == sim::WarpState::Exiting,
            "all ships arrive on the same boundary");
        expect(SimulationTravelTestAccess::exit_clear(world, actor, scene, actor.body.position),
            "arrival area separates the entire fleet");
    }
}

void same_tick_exits() {
    using graph_tests::expect;
    GateFixture fixture;
    auto& world = fixture.world;
    const auto first_id = fixture.add(0);
    const auto second_id = fixture.add(1);
    const auto already_remote = fixture.add(2, 0.0001);
    const auto first_route = fixture.route(first_id, 0, 2);
    const auto second_route = fixture.route(second_id, 1, 2);
    expect(world.start_warp_route_for_ship(first_id, first_route).success &&
        world.start_warp_route_for_ship(second_id, second_route).success, "T19 submit equal-time arrivals");
    auto* first = sim::WorldGeometryFixture::find_ship_for_setup(world, first_id);
    auto* second = sim::WorldGeometryFixture::find_ship_for_setup(world, second_id);
    for (unsigned i = 0; i != 2000 && !second->warp_drive.transit_id(); ++i) fixture.step();
    expect(first->warp_drive.transit_id() && second->warp_drive.transit_id() &&
        first->warp_drive.execution.admitted_tick + first->warp_drive.execution.transit_ticks ==
        second->warp_drive.execution.admitted_tick + second->warp_drive.execution.transit_ticks, "T19 common due, independent slots");
    const auto* target = world.find_beacon(fixture.systems[2].beacon_id);
    const auto entrance = [&] { return target->body.position + sim::Vec2{target->safe_exit_radius, 0}; };
    // Искусственные препятствия только для подготовки: одинаковые координаты в чужой сцене
    // и последнее положение третьего уже находящегося в транзите корабля.
    auto* ghost = sim::WorldGeometryFixture::find_ship_for_setup(world, already_remote);
    ghost->body.position = ghost->previous_position = entrance();
    sim::WorldGeometryFixture::admit_test_transit(world, ghost->id);
    sim::Asteroid distant{};
    distant.motion = sim::AsteroidMotion::Inertial;
    distant.id = 900034;
    distant.current_system_id = fixture.systems[0].system_id;
    distant.body.position = distant.previous_position = entrance();
    distant.radius = 1e4;
    distant.body.mass = 4e7;
    distant.body.inertia = 8e9;
    sim::WorldGeometryFixture::insert_asteroid(world, distant);
    const auto& star = world.find_star_system(fixture.systems[2].system_id)->celestial_bodies.front();
    const auto star_radius = star.radius;
    sim::WorldGeometryFixture::set_body_radius(world, fixture.systems[2].system_id, star.id, 3e9);
    const auto due = first->warp_drive.execution.admitted_tick + first->warp_drive.execution.transit_ticks;
    for (unsigned i = 0; i != 2000 && world.tick() < due; ++i) fixture.step();
    expect(world.tick() == due, "T19 reach scheduled boundary");
    expect(first->warp_drive.execution.issue == sim::WarpIssue::WaitingExit &&
        second->warp_drive.execution.issue == sim::WarpIssue::WaitingExit, "T17 celestial body blocks both exits");
    sim::WorldGeometryFixture::set_body_radius(world, fixture.systems[2].system_id, star.id, star_radius);
    ghost->body.position = ghost->previous_position = entrance();
    sim::WorldGeometryFixture::place_asteroid(world, distant.current_system_id, distant.id, entrance());
    const auto second_token = second->warp_drive.transit_id();
    const auto second_energy = second->warp_energy_j;
    for (unsigned i = 0; i != 2000 && first->warp_drive.execution.state == sim::WarpState::Transit; ++i) fixture.step();
    expect(first->warp_drive.execution.current_route_index == 1 && first->physically_present() &&
        second->warp_drive.execution.current_route_index == 1 && second->physically_present() &&
        (first->body.position - second->body.position).length() > 0 &&
        second->warp_energy_j == second_energy && !second->warp_drive.transit_id(),
        "T19 simultaneous arrivals use separate positions without another debit");
    const auto original_index = second->warp_drive.execution.current_route_index;
    const auto arrived_phase = second->warp_drive.execution.state;
    const std::uint32_t arrived_scene = second->current_system_id;
    SimulationTravelTestAccess::replay(world, second_id, second_token);
    fixture.step();
    expect(second->warp_drive.execution.state == arrived_phase && second->current_system_id == arrived_scene &&
        second->physically_present() && !second->warp_drive.transit_id(),
        "T19 repeat must not change arrival phase or create a new live operation");
    expect(second->warp_drive.execution.current_route_index == original_index && second->warp_energy_j == second_energy,
        "T19 no repeated arrival effect on later boundary");
}

void tangent_station() {
    using graph_tests::expect;
    GateFixture f;
    auto& w=f.world;
    const auto id=f.add(0);
    auto& ship=*sim::WorldGeometryFixture::find_ship_for_setup(w, id);
    auto* station = &sim::WorldGeometryFixture::station_for_setup(w, scenarios::lr5_solar_station);
    station->current_system_id=ship.current_system_id;
    station->body.position=ship.body.position + sim::Vec2{1000,0};
    station->ports.clear();
    station->colliders={{{0,0},20}};
    ship.colliders={{{0,0},10}};
    ship.body.angle=0;
    const auto center=station->world_point({0,0});
    const auto& scene=*w.find_star_system(ship.current_system_id);
    for(const double gap:{-0.01,0.0,0.01}) {
        const auto candidate=center+sim::Vec2{30+gap,0};
        ship.body.position=ship.previous_position=candidate;
        ship.body.velocity=station->body.velocity;
        const auto clear=SimulationTravelTestAccess::exit_clear(w, ship, scene, candidate);
        SimulationTravelTestAccess::resolve(w);
        const auto unchanged=(ship.body.position-candidate).length()==0;
        expect(clear==unchanged&&clear==(gap>=0),"T18 prediction and physical solver agree at exact contact");
    }
    std::cout<<"T18 PASS exact tangent, station gap, inert hull and foreign-scene obstacles\n";
    std::cout<<"T19 PASS two same-tick exits and a repeated real token ignored in the same scene\n";
}

} // namespace

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        rejected_reset_keeps_accepted_transit();
        parallel_gate_two_directions();
        fleet_arrival();
        same_tick_exits();
        tangent_station();
        sim::NavigationNetwork graph;
        graph.add_node({10, 100});
        graph.add_node({20, 200});
        sim::RouteEdge slow;
        slow.from_node_id = 10;
        slow.to_node_id = 20;
        slow.estimated_time = 9;
        graph.add_edge(slow);
        auto faster = slow;
        faster.estimated_time = 1;
        graph.add_edge(faster);
        const auto alternatives = sim::RoutePlanner{}.find_routes(graph, 10, 20, sim::RouteCostMode::Fast, 2);
        expect(alternatives.size() == 2 && alternatives[0].beacon_ids == alternatives[1].beacon_ids
            && alternatives[0].legs[0].edge == graph.edges()[1].id,
            "production adapter disambiguates identical beacon pairs by exact EdgeId");

        expect(graph.set_edge_snapshot(graph.edges()[1].id, true, true, 100000.0),
            "apply actor-specific hazard to an edge snapshot");
        const auto safer = sim::RoutePlanner{}.find_routes(graph, 10, 20, sim::RouteCostMode::Safe, 2);
        expect(safer.size() == 2 && safer.front().legs.front().edge == graph.edges()[0].id &&
            safer.back().legs.front().quote.metrics.duration == alternatives.front().legs.front().quote.metrics.duration &&
            safer.back().legs.front().quote.metrics.use.energy_j ==
                alternatives.front().legs.front().quote.metrics.use.energy_j,
            "context changes order but does not change physical time or energy");

        auto simulation = scenarios::make_lr5_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(simulation);
        if (simulation.active_spacecraft().docked()) simulation.try_toggle_docking();
        const auto& beacons = simulation.active_star_system().navigation_beacons;
        const auto earth = std::ranges::find_if(beacons, [](const auto& b) { return b.name == "Earth: beacon 1"; });
        const auto saturn = std::ranges::find_if(beacons, [](const auto& b) { return b.name == "Saturn: beacon 1"; });
        expect(earth != beacons.end() && saturn != beacons.end(), "Solar demo beacons present");
        auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(simulation);
        const auto ship_id = ship.id;
        ship.body.position = earth->body.position;
        ship.previous_position = earth->body.position;
        ship.body.velocity = earth->body.velocity;
        const auto routes = simulation.preview_warp_routes_to_beacon(saturn->id, sim::RouteCostMode::Fast);
        if (!routes.success) std::cerr << routes.error << '\n';
        expect(routes.success, "production preview");
        const auto direct = std::ranges::find_if(routes.routes, [](const auto& route) { return route.legs.size() == 1; });
        expect(direct != routes.routes.end(), "preview includes explicit direct corridor");
        const auto& selected = direct->legs.front();
        expect(selected.quote.metrics.use.energy_j > 0, "corridor consumes warp charge, not thrust fuel");
        expect(simulation.set_warp_edge_status(selected.edge, false, true), "can close explicit edge");
        const double initial = ship.warp_energy_j;
        expect(!simulation.start_warp_route(*direct).success && ship.warp_energy_j == initial,
            "stale preview is refused without debit");
        expect(simulation.set_warp_edge_status(selected.edge, true, true), "edge reopens");
        expect(simulation.start_warp_route(*direct).success, "start through production API");
        expect(!simulation.docking_solution().has_port && !simulation.try_toggle_docking().success,
               "T20 active preparation hides the docking offer and refuses the same command");
        expect(simulation.cancel_warp_route() && ship.warp_energy_j == initial, "pre-entry cancel");
        expect(simulation.start_warp_route(*direct).success, "restart through production API");
        auto step = [&] { simulation.step(sim::constants::fixed_time_step, {}); };
        for (int i = 0; i < 2400 && ship.warp_drive.execution.state != sim::WarpState::Transit; ++i) step();
        expect(ship.warp_drive.execution.state == sim::WarpState::Transit && ship.warp_drive.transit_id() != 0,
            "admitted to explicit corridor");
        expect(ship.warp_energy_j == initial - selected.quote.metrics.use.energy_j
            && ship.warp_drive.execution.transit_ticks == selected.quote.metrics.duration, "one debit and quoted duration");
        expect(!simulation.cancel_warp_route(), "no cancellation after acceptance");
        expect(ship.warp_drive.transit_progress_at(simulation.tick()) == 0.0 &&
            !ship.physically_present_in(ship.current_system_id) &&
            !simulation.docking_solution().has_port, "T20–T21 transit has no departure-scene presence");

        expect(simulation.set_warp_edge_status(selected.edge, false, false), "closure after acceptance");
        for (travel::Tick i = 1; i < selected.quote.metrics.duration; ++i) {
            step();
            if (i == selected.quote.metrics.duration / 2) {
                const auto before = simulation.tick();
                const auto expected = static_cast<double>(i) / selected.quote.metrics.duration;
                expect(ship.warp_drive.transit_progress_at(before) == expected &&
                    ship.warp_drive.execution.state_timer == 0.0, "T20 midpoint uses scheduled time, not sleeping timer");
                simulation.step(0, {});
                expect(simulation.tick() == before && ship.warp_drive.transit_progress_at(before) == expected,
                    "T21 pause and inspection cannot advance the clock");
            }
        }
        expect(simulation.tick() == ship.warp_drive.execution.admitted_tick + selected.quote.metrics.duration - 1
            && ship.warp_drive.execution.state == sim::WarpState::Transit, "no early arrival");
        const auto active_transit = ship.warp_drive.transit_id();
        const auto neighbor = std::ranges::find_if(simulation.spacecrafts(), [&](const auto& candidate) {
            return candidate.id != ship.id && candidate.alive();
    });
        expect(neighbor != simulation.spacecrafts().end(), "exit blocker available");
        auto* blocker = sim::WorldGeometryFixture::find_ship_for_setup(simulation, neighbor->id);
        blocker->docking.reset();
        blocker->current_system_id = ship.current_system_id;
        const auto direction = (saturn->body.position - earth->body.position).normalized();
        blocker->body.position = saturn->body.position + direction * saturn->safe_exit_radius;
        blocker->previous_position = blocker->body.position;
        blocker->body.velocity = saturn->body.velocity;
        const auto entrance = [&] {
            return saturn->body.position + (saturn->body.position - earth->body.position).normalized()
                * saturn->safe_exit_radius;
        };
        const auto waiting = [&] {
            expect(ship.warp_drive.execution.state == sim::WarpState::Transit
                && ship.warp_drive.transit_id() == active_transit
                && ship.warp_drive.execution.issue == sim::WarpIssue::WaitingExit
                && !ship.physically_present()
                && ship.warp_drive.transit_progress_at(simulation.tick()) == 1.0
                && ship.warp_energy_j == initial - selected.quote.metrics.use.energy_j,
                "T17 T20–T21 unsafe exit retains token/debit, no presence and visible full progress");
        };
        const auto original_hull = blocker->colliders;
        const auto obstruction = saturn->safe_exit_radius * 0.5 + 1000;
        blocker->colliders = {{{}, obstruction}};
        for (int retry = 0; retry < 3; ++retry) {
            blocker->body.position = blocker->previous_position = entrance();
            blocker->body.velocity = saturn->body.velocity;
            step();
            waiting();
        }
        blocker->colliders = original_hull;
        blocker->body.position += sim::Vec2{10000.0, 0.0};
        blocker->previous_position = blocker->body.position;
        sim::Asteroid rock{};
        rock.id = 900001;
        rock.motion = sim::AsteroidMotion::Inertial;
        rock.current_system_id = ship.current_system_id;
        rock.body.position = rock.previous_position = entrance();
        rock.body.velocity = saturn->body.velocity;
        rock.radius = obstruction;
        rock.body.mass = 4.0e7;
        rock.body.inertia = 8.0e9;
        sim::WorldGeometryFixture::insert_asteroid(simulation, rock);
        for (int retry = 0; retry < 3; ++retry) {
            sim::WorldGeometryFixture::place_asteroid(simulation, rock.current_system_id, rock.id,
                entrance(), saturn->body.velocity);
            step();
            waiting();
        }
        sim::WorldGeometryFixture::clear_asteroids(simulation);

        auto& station = sim::WorldGeometryFixture::station_for_setup(simulation, scenarios::lr5_solar_station);
        const auto original_colliders = station.colliders;
        const auto local_exit = [&] {
            return sim::rotated(entrance() - station.structural_origin(), -station.body.angle);
        };
        for (int retry = 0; retry < 3; ++retry) {
            station.colliders = {{local_exit(), obstruction}};
            step();
            waiting();
        }
        station.colliders = original_colliders;

        // Меняем только радиус тела для подготовки входных данных.
        // Увеличение, а не перемещение, сохраняет штатную орбиту и маяк.
        const auto& system = scenarios::require_lr5_solar_system(simulation);
        const auto& planet = system.celestial_bodies.front();
        const auto initial_radius = planet.radius;
        for (int retry = 0; retry < 3; ++retry) {
            sim::WorldGeometryFixture::set_body_radius(simulation, system.id, planet.id,
                (entrance() - planet.body.position).length() + obstruction);
            step();
            waiting();
        }
        sim::WorldGeometryFixture::set_body_radius(simulation, system.id, planet.id, initial_radius);
        // То же расположение станции и щит, но свободное место между коллайдерами.
        station.colliders = {{local_exit() + sim::Vec2{160.0, 0.0}, 28.0},
                             {local_exit() - sim::Vec2{160.0, 0.0}, 28.0}};
        rock.body.position = rock.previous_position = entrance();
        rock.alive = false;
        sim::WorldGeometryFixture::insert_asteroid(simulation, rock);
        step();
        station.colliders = original_colliders;
        expect(ship.physically_present_in(ship.current_system_id), "T18 T21 empty station gap and dead rock do not block");
        expect(ship.warp_drive.execution.current_route_index == 1 && ship.id == ship_id
            && ship.warp_energy_j == initial - selected.quote.metrics.use.energy_j,
            "admitted segment arrives once with original ship and unchanged debit");
        expect((ship.body.position - saturn->body.position).length() <= saturn->safe_exit_radius + 100.0,
            "actual exit at selected endpoint");

        auto departed = scenarios::make_lr5_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(departed);
        if (departed.active_spacecraft().docked()) departed.try_toggle_docking();
        auto& drifting = sim::WorldGeometryFixture::active_ship_for_setup(departed);
        const auto* anchor = departed.find_beacon(earth->id);
        drifting.body.position = drifting.previous_position = anchor->body.position;
        drifting.body.velocity = anchor->body.velocity;
        const auto offered = departed.preview_warp_routes_to_beacon(saturn->id, sim::RouteCostMode::Fast);
        expect(offered.success && departed.start_warp_route(offered.routes.front()).success, "T14 prepare");
        for (int i = 0; i < 2400 && drifting.warp_drive.execution.state == sim::WarpState::Preparing; ++i)
            departed.step(sim::constants::fixed_time_step,{});
        expect(drifting.warp_drive.execution.state == sim::WarpState::Opening, "T14 opening");
        const auto before_energy = drifting.warp_energy_j;
        const auto before_fuel = drifting.fuel_mass;
        // Сам корабль уходит из радиуса в ходе открытия, а не телепортируется в проверке.
        drifting.body.velocity.x += 3 * anchor->activation_radius / drifting.warp_drive.settings.opening_duration;
        for (int i = 0; i < 2400 && drifting.warp_drive.execution.state == sim::WarpState::Opening; ++i)
            departed.step(sim::constants::fixed_time_step,{});
        expect(drifting.warp_drive.execution.issue == sim::WarpIssue::DepartureChanged && !drifting.warp_drive.active()
            && !drifting.warp_drive.transit_id()
            && drifting.warp_energy_j == before_energy && drifting.fuel_mass == before_fuel,
            "T14 physically drifted outside during opening: no admission or debit");
        drifting.body.position = drifting.previous_position = anchor->body.position;
        drifting.body.velocity = anchor->body.velocity;
        expect(departed.start_warp_route(offered.routes.front()).success, "T14 fresh request recovers");
        expect(departed.cancel_warp_route_for_ship(drifting.id), "T14 explicit ship cancellation");
        drifting.body.position = anchor->body.position + sim::Vec2{anchor->activation_radius, 0.0};
        expect(departed.start_warp_route(offered.routes.front()).success, "T15 radius equality allowed");
        expect(departed.cancel_warp_route(), "T15 clear boundary setup");
        drifting.body.position.x = std::nextafter(drifting.body.position.x, std::numeric_limits<double>::infinity());
        const auto outside = departed.start_warp_route(offered.routes.front());
        expect(!outside.success && outside.issue == sim::WarpIssue::DepartureChanged,
            "T15 first representable point outside boundary rejected");

        drifting.body.position = drifting.previous_position = anchor->body.position;
        const auto free_preview = departed.preview_free_warp(saturn->id, {10000000, 1000000, 1});
        if (!free_preview.success) std::cerr << "free preview: " << free_preview.error << '\n';
        expect(free_preview.success && free_preview.routes.front().implicit_at(0), "T15 free warp preview");
        drifting.body.position = anchor->body.position + sim::Vec2{anchor->activation_radius, 0.0};
        expect(departed.start_warp_route(free_preview.routes.front()).success, "T15 free radius equality");
        expect(departed.cancel_warp_route(), "T15 clear free boundary setup");
        drifting.body.position.x = std::nextafter(drifting.body.position.x, std::numeric_limits<double>::infinity());
        const auto free_outside = departed.start_warp_route(free_preview.routes.front());
        expect(!free_outside.success && free_outside.issue == sim::WarpIssue::DepartureChanged,
            "T15 implicit departure beyond shared radius refused");
        drifting.body.position = drifting.previous_position = anchor->body.position;
        expect(departed.start_warp_route_for_ship(drifting.id, free_preview.routes.front(), false).success,
            "T15 begin free warp with live stock");
        for (int i = 0; i < 2400 && drifting.warp_drive.execution.state == sim::WarpState::Preparing; ++i)
            departed.step(sim::constants::fixed_time_step,{});
        expect(drifting.warp_drive.execution.state == sim::WarpState::Opening, "T15 free charge changes while opening");
        drifting.set_warp_energy(0);
        for (int i = 0; i < 2400 && drifting.warp_drive.execution.state == sim::WarpState::Opening; ++i)
            departed.step(sim::constants::fixed_time_step,{});
        expect(drifting.warp_drive.execution.issue == sim::WarpIssue::InsufficientResources &&
            !drifting.warp_drive.transit_id() && drifting.warp_energy_j == 0,
            "T15 insufficient free warp charge has concrete cause");

        auto reroute = scenarios::make_lr5_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(reroute);
        if (reroute.active_spacecraft().docked()) reroute.try_toggle_docking();
        auto& traveler = sim::WorldGeometryFixture::active_ship_for_setup(reroute);
        const auto* departure = reroute.find_beacon(earth->id);
        expect(departure != nullptr, "same seeded demo");
        traveler.body.position = departure->body.position;
        traveler.previous_position = traveler.body.position;
        traveler.body.velocity = departure->body.velocity;
        const auto open = reroute.preview_warp_routes_to_beacon(saturn->id, sim::RouteCostMode::Fast);
        expect(open.success, "second preview exists");
        const auto original = std::ranges::find_if(open.routes, [](const auto& route) { return route.legs.size() == 1; });
        expect(original != open.routes.end() && reroute.start_warp_route(*original).success, "start before closure");
        const auto closed = original->legs[0].edge;
        for (int i = 0; i < 2400 && traveler.warp_drive.execution.state != sim::WarpState::Opening; ++i)
            reroute.step(sim::constants::fixed_time_step, {});
        expect(traveler.warp_drive.execution.state == sim::WarpState::Opening, "opening phase reached before closure");
        const auto opening_ticks = travel::duration_ticks(traveler.warp_drive.settings.opening_duration).value();
        while (traveler.warp_drive.execution.phase_ticks + 1 < opening_ticks)
            reroute.step(sim::constants::fixed_time_step, {});
        const auto paused_phase = traveler.warp_drive.execution.phase_ticks;
        reroute.step(0, {});
        expect(traveler.warp_drive.execution.phase_ticks == paused_phase, "pause does not advance travel");

        expect(reroute.set_warp_edge_status(closed, false, true), "closure before acceptance");
        const double before_replan = traveler.warp_energy_j;
        for (int i = 0; i < 2400 && traveler.warp_drive.active()
            && traveler.warp_drive.execution.route.legs[0].edge == closed; ++i) {
            reroute.step(sim::constants::fixed_time_step, {});
        }
        expect(traveler.warp_drive.active() && traveler.warp_drive.execution.route.legs[0].edge != closed
            && traveler.warp_drive.execution.route.beacon_ids.back() == saturn->id, "remaining route replanned");
        expect(traveler.warp_energy_j == before_replan, "rejected first segment not debited");

        auto factions_sim = scenarios::make_lr5_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(factions_sim);
        if (factions_sim.active_spacecraft().docked()) factions_sim.try_toggle_docking();
        auto& citizen = sim::WorldGeometryFixture::active_ship_for_setup(factions_sim);
        const auto* start = factions_sim.find_beacon(earth->id);
        citizen.body.position = start->body.position;
        citizen.previous_position = start->body.position;
        citizen.body.velocity = start->body.velocity;
        const auto public_routes = factions_sim.preview_warp_routes_to_beacon(saturn->id, sim::RouteCostMode::Fast);
        expect(public_routes.success && public_routes.routes.front().legs.size() == 1, "public direct route");
        const auto direct_route = public_routes.routes.front();
        const auto direct_edge = direct_route.legs.front().edge;
        factions_sim.set_ship_faction(citizen.id, 1);
        factions_sim.set_edge_policy(direct_edge, {factions::AccessPolicy::OwnerOnly, 2});
        factions_sim.diplomacy().set_relationship(1, 2, 100);
        const auto other_routes = factions_sim.preview_warp_routes_to_beacon(saturn->id, sim::RouteCostMode::Fast);
        expect(other_routes.success && other_routes.routes.front().legs.front().edge != direct_edge,
            "positive relationship cannot open owner-only edge");
        factions_sim.set_ship_faction(citizen.id, 2);
        expect(factions_sim.start_warp_route(direct_route).success, "owner can start existing quote");
        for (int i = 0; i < 2400 && citizen.warp_drive.execution.state != sim::WarpState::Opening; ++i)
            factions_sim.step(sim::constants::fixed_time_step, {});
        expect(citizen.warp_drive.execution.state == sim::WarpState::Opening, "reached live entry check");
        const double before_refusal = citizen.warp_energy_j;
        factions_sim.set_edge_policy(direct_edge, {factions::AccessPolicy::Closed, 2});
        for (int i = 0; i < 2400 && citizen.warp_drive.active() &&
            citizen.warp_drive.execution.route.legs.front().edge == direct_edge; ++i)
            factions_sim.step(sim::constants::fixed_time_step, {});
        expect(citizen.warp_drive.active() && citizen.warp_drive.execution.route.legs.front().edge != direct_edge
            && citizen.warp_energy_j == before_refusal, "revocation repairs route before debit");
        expect(factions_sim.cancel_warp_route(), "cancel not-yet-admitted alternative");
        factions_sim.set_edge_policy(direct_edge, {factions::AccessPolicy::OwnerOnly, 2});
        expect(factions_sim.start_warp_route(direct_route).success, "restored explicit grant");
        for (int i = 0; i < 2400 && citizen.warp_drive.execution.state != sim::WarpState::Transit; ++i)
            factions_sim.step(sim::constants::fixed_time_step, {});
        expect(citizen.warp_drive.execution.state == sim::WarpState::Transit, "admitted before later revocation");
        const double after_admission = citizen.warp_energy_j;
        factions_sim.set_edge_policy(direct_edge, {factions::AccessPolicy::Closed, 2});
        for (travel::Tick i = 0, deadline = citizen.warp_drive.execution.transit_ticks + 2400;
            i < deadline && citizen.warp_drive.execution.state == sim::WarpState::Transit; ++i)
            factions_sim.step(sim::constants::fixed_time_step, {});
        expect(citizen.warp_drive.execution.current_route_index == 1 && citizen.warp_energy_j == after_admission,
            "revocation cannot interrupt accepted transit or charge a second time");
    });
}
