#include "graph_test_support.hpp"
#include <sim/simulation.hpp>

#include <algorithm>

namespace {
sim::WorldDefinition example(std::uint32_t active, double mass) {
    sim::WorldDefinition d;
    sim::Galaxy galaxy;
    galaxy.id = 1;
    galaxy.name = "made by test";
    sim::StarSystem system;
    system.id = 2;
    system.name = "one body";
    sim::CelestialBody star;
    star.id = 3;
    star.type = sim::CelestialBodyType::Star;
    star.mass = mass;
    star.radius = 1e5;
    system.celestial_bodies.push_back(star);
    galaxy.star_systems.push_back(std::move(system));
    d.universe.galaxies.push_back(std::move(galaxy));
    sim::Spacecraft ship;
    ship.id = active;
    ship.current_system_id = 2;
    ship.body.position = ship.previous_position = {1e7,0};
    ship.body.mass = ship.total_mass();
    d.spacecraft.push_back(std::move(ship));
    d.active_ship = active;
    return d;
}

void exit_at_physical_pair(double orbital_radius, bool blocked) {
    using graph_tests::expect;
    auto d = example(30, 1e17);
    auto& galaxy = d.universe.galaxies.front();
    auto& origin = galaxy.star_systems.front();
    sim::NavigationBeacon start;
    start.id = 6;
    start.type = sim::NavigationBeaconType::Interstellar;
    start.parent_body_id = 3;
    start.activation_radius = 100;
    start.orbit.semi_major_axis = 1e7;
    origin.navigation_beacons.push_back(start);
    sim::StarSystem destination;
    destination.id = 10;
    destination.interstellar_position_ly = {1,0};
    sim::CelestialBody primary;
    primary.id = 11;
    primary.type = sim::CelestialBodyType::Star;
    primary.mass = 1e17;
    primary.radius = 1e3;
    auto companion = primary;
    companion.id = 12;
    companion.parent_body_id = 11;
    companion.orbit.semi_major_axis = 1e6;
    destination.celestial_bodies = {primary, companion};
    auto target = start;
    target.id = 13;
    target.parent_body_id = 11;
    target.orbit.semi_major_axis = orbital_radius;
    destination.navigation_beacons.push_back(target);
    galaxy.star_systems.push_back(std::move(destination));
    d.circular_pair = sim::CircularPairDefinition{10,11,12,1e6,0.0,{},{}};
    d.beacon_placements.push_back({30,6});
    auto& graph = d.universe.navigation_network.route_graph;
    graph.add_node({20,6});
    graph.add_node({21,13});
    sim::RouteEdge gate;
    gate.from_node_id = 20;
    gate.to_node_id = 21;
    gate.gate_id = 22;
    gate.estimated_time = .25;
    gate.type = sim::RouteEdgeType::Interstellar;
    gate.travel_use.energy_j = 12;
    graph.add_edge(gate);
    sim::Simulation world(std::move(d));
    const auto energy = world.active_spacecraft().warp_energy_j;
    const auto route = world.preview_warp_routes_to_beacon(13);
    expect(route.success && world.start_warp_route(route.routes.front()).success, "A26 begin actual physical crossing");
    for (unsigned i = 0; i < 1600; ++i) {
        world.step(sim::constants::fixed_time_step,{});
        const auto& ship = world.active_spacecraft();
        if (ship.warp_drive.issue == sim::WarpIssue::WaitingExit || ship.current_system_id == 10) break;
    }
    const auto& ship = world.active_spacecraft();
    const auto centre = world.gravity_source(10,11).value();
    const auto* anchor = world.find_beacon(13);
    expect(centre.position.length() > 400'000 &&
        std::abs((anchor->body.position - centre.position).length() - orbital_radius) < 1e-8,
        "A26 endpoint is anchored to the physical centre, not the reference orbit");
    expect(ship.warp_energy_j == energy - 12 && (blocked ?
        !ship.physically_present() && ship.warp_drive.issue == sim::WarpIssue::WaitingExit :
        ship.physically_present_in(10)),
        "A26 exit test uses physical centre consistently on both sides of the hull threshold");
}

}

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        exit_at_physical_pair(900,true);
        exit_at_physical_pair(1100,false);
        auto orbital_case = example(9,1e24).universe.galaxies.front().star_systems.front();
        auto planet = orbital_case.celestial_bodies.front();
        planet.id = 4;
        planet.parent_body_id = 3;
        planet.mass = 1e20;
        planet.orbit.semi_major_axis = 1e8;
        auto moon = planet;
        moon.id = 5;
        moon.parent_body_id = 4;
        moon.orbit.semi_major_axis = 1e6;
        orbital_case.celestial_bodies.push_back(planet);
        orbital_case.celestial_bodies.push_back(moon);
        auto reversed = orbital_case;
        std::ranges::reverse(reversed.celestial_bodies);
        sim::OrbitalMotionSystem motion;
        motion.update(orbital_case, 3600);
        motion.update(reversed, 3600);
        for (const auto& body : orbital_case.celestial_bodies) {
            const auto* other = sim::find_celestial_body(reversed, body.id);
            expect(other && (other->body.position - body.body.position).length() == 0 &&
                   (other->body.velocity - body.body.velocity).length() == 0, "oracle by ID independent of storage order");
        }
        auto pair_case = example(9,1e24);
        auto& pair_system = pair_case.universe.galaxies.front().star_systems.front();
        auto companion = pair_system.celestial_bodies.front();
        companion.id = 4;
        companion.parent_body_id = 3;
        companion.mass = 4e23;
        companion.orbit.semi_major_axis = 1e8;
        pair_system.celestial_bodies.push_back(companion);
        constexpr double separation = 1e8;
        constexpr double phase = .4;
        constexpr double epoch = 12.0;
        constexpr double primary_mass = 1e24;
        const double omega = -std::sqrt(sim::constants::gravitational_constant *
            (primary_mass + companion.mass) / (separation * separation * separation));
        pair_case.circular_pair = sim::CircularPairDefinition{2, 3, 4, separation, phase, "same", "same", epoch, true};
        auto reordered_pair = pair_case;
        auto& reversed_bodies = reordered_pair.universe.galaxies.front().star_systems.front().celestial_bodies;
        std::ranges::reverse(reversed_bodies);
        for (auto& body : reversed_bodies) body.name = "renamed";
        sim::Simulation reversed_pair(std::move(reordered_pair), 42);
        sim::Simulation paired(std::move(pair_case), 42);
        for (auto tick : {0, 1, 120}) {
            while (paired.tick() < static_cast<unsigned>(tick)) {
                paired.step(sim::constants::fixed_time_step,{});
                reversed_pair.step(sim::constants::fixed_time_step,{});
            }
            const auto one = paired.gravity_source(2, 3).value();
            const auto two = paired.gravity_source(2, 4).value();
            const auto delta = two.position - one.position;
            const auto speed = two.velocity - one.velocity;
            const auto angle = omega * (paired.time() - epoch) + phase;
            const sim::Vec2 expected_delta{separation * std::cos(angle), separation * std::sin(angle)};
            expect((delta - expected_delta).length() < 4e-8 &&
                (speed - sim::perpendicular(expected_delta) * omega).length() < 1e-10,
                "A24 separation, phase, period law, and derivative use one moment");
            expect((one.position * one.mass + two.position * two.mass).length() /
                (one.mass + two.mass) < 1e-8 &&
                (one.velocity * one.mass + two.velocity * two.mass).length() /
                (one.mass + two.mass) < 1e-12, "A24 stationary barycenter of co-comparable masses");
            for (auto id : {3U, 4U}) {
                const auto source = paired.gravity_source(2, id).value();
                const auto* body = sim::find_celestial_body(paired.active_star_system(), source.body_id);
                const auto other = reversed_pair.gravity_source(2, id).value();
                expect((source.position - other.position).length() == 0 &&
                    (source.velocity - other.velocity).length() == 0, "A24 renamed or reversed records do not control pair identity");
                expect((source.position - body->body.position).length() == 0 &&
                       (source.velocity - body->body.velocity).length() == 0, "published pair shares physical coordinates");
            }
        }
        expect(paired.toggle_gravity_source(4) && paired.gravity_source(2, 3)->enabled &&
               !paired.gravity_source(2, 4)->enabled && !paired.toggle_gravity_source(990),
               "gravity control uses body ID, not display name");
        sim::Simulation world(example(9,1e24), 42);
        expect(world.stations().empty() && world.asteroids().empty() && world.route_graph().nodes().empty() &&
               world.spacecrafts().size() == 1 && world.active_spacecraft_id_value() == 9, "no implicit LR-5 profile");
        auto two_systems = example(9,1e24);
        auto foreign = two_systems.universe.galaxies.front().star_systems.front();
        foreign.id = 10;
        foreign.celestial_bodies.front().id = 11;
        two_systems.universe.galaxies.front().star_systems.push_back(foreign);
        sim::Simulation diagnostic(std::move(two_systems),42);
        const sim::Vec2 sample{1e7,0};
        const auto local = diagnostic.gravity_contribution_at(2,3,sample);
        const auto distant = diagnostic.gravity_contribution_at(10,11,sample);
        const auto total = diagnostic.gravity_acceleration_at(sample);
        expect(local && distant && local->x < 0 && !diagnostic.gravity_contribution_at(2,11,sample) &&
            !diagnostic.toggle_gravity_source(11) && diagnostic.toggle_gravity_source(3) &&
            (total - diagnostic.gravity_acceleration_at(sample) - *local).length() < 1e-12 &&
            (diagnostic.gravity_contribution_at(10,11,sample).value() - *distant).length() == 0,
            "only explicitly selected local body's contribution changes");
        const auto generation = world.session_generation();
        world.step(sim::constants::fixed_time_step,{});
        expect(world.tick() == 1 && world.active_spacecraft().body.velocity.x < 0, "arbitrary single-star profile follows normal gravity");
        const auto invalid = [&](auto broken) {
            bool refused = false;
            try { world.reset(std::move(broken), 871); } catch (const std::invalid_argument&) { refused = true; }
            expect(refused && world.tick() == 1 && world.session_generation() == generation &&
                world.active_spacecraft_id_value() == 9, "failed load cannot change the active world");
        };
        auto broken = example(11, 1e25);
        broken.active_ship = 99;
        invalid(std::move(broken));
        auto cycle = example(11, 1e25);
        cycle.universe.galaxies.front().star_systems.front().celestial_bodies.front().parent_body_id = 3;
        invalid(std::move(cycle));
        auto parabolic = example(11,1e25);
        auto invalid_moon = moon;
        invalid_moon.parent_body_id = 3;
        invalid_moon.orbit.eccentricity = 1;
        parabolic.universe.galaxies.front().star_systems.front().celestial_bodies.push_back(invalid_moon);
        invalid(std::move(parabolic));
        auto absent_parent = example(11,1e25);
        invalid_moon.orbit.eccentricity = .1;
        invalid_moon.parent_body_id = 199;
        absent_parent.universe.galaxies.front().star_systems.front().celestial_bodies.push_back(invalid_moon);
        invalid(std::move(absent_parent));
        auto wrong_mass = example(11, -1.0);
        invalid(std::move(wrong_mass));
        auto duplicate = example(11,1e25);
        duplicate.spacecraft.push_back(duplicate.spacecraft.front());
        invalid(std::move(duplicate));
        auto docked = example(9,1e24);
        auto make_station = [](std::uint32_t id, double pos) {
            sim::OrbitalStation station;
            station.id = id;
            station.name = "same";
            station.current_system_id = 2;
            station.orbit_parent_body_id = 3;
            station.body.position = {pos,0};
            station.ports.push_back({});
            return station;
        };
        docked.stations = {make_station(12, 1e8), make_station(14, 2e8)};
        docked.spacecraft.push_back(docked.spacecraft.front());
        docked.spacecraft.back().id = 10;
        docked.spacecraft.front().docking = sim::DockingReference{12,0};
        docked.spacecraft.back().docking = sim::DockingReference{14,0};
        docked.stations.front().ports.front().occupied_ship = 9;
        docked.stations.back().ports.front().occupied_ship = 10;
        sim::Simulation fleet(docked);
        fleet.active_spacecraft().warp_energy_j = 0;
        fleet.active_spacecraft().hit_points *= 0.5;
        expect(fleet.find_spacecraft(10)->warp_energy_j == docked.spacecraft.back().warp_energy_j &&
            fleet.find_spacecraft(10)->hit_points == docked.spacecraft.back().hit_points &&
            fleet.find_station(12)->ports.front().occupied_ship == 9 &&
            fleet.find_station(14)->ports.front().occupied_ship == 10, "A28 independent hulls and port zero by station ID");
        auto field = docked;
        field.stations.back().body.position = field.stations.front().body.position;
        field.stations.front().shield_radius = 400;
        field.stations.back().shield_radius = 9000;
        field.initial_field_stations = {14};
        auto reordered_field = field;
        std::ranges::reverse(reordered_field.stations);
        sim::Simulation field_one(field, 871);
        sim::Simulation field_two(reordered_field, 871);
        expect(!field_one.asteroids().empty() && field_one.asteroids().size() == field_two.asteroids().size(),
            "A28 explicit field is present in both orders");
        for (std::size_t n = 0; n < field_one.asteroids().size(); ++n) {
            const auto& left = field_one.asteroids()[n];
            const auto& right = field_two.asteroids()[n];
            expect(left.id == right.id && (left.body.position - right.body.position).length() == 0 &&
                (left.body.position - field_one.find_station(14)->structural_origin()).length() >= 9400 - 1e-8,
                "A28 initial field uses configured station clearance, independent of order");
        }
        expect(field_one.find_nearest_station(2, field_one.find_station(12)->structural_origin())->id == 12 &&
            field_two.find_nearest_station(2, field_two.find_station(12)->structural_origin())->id == 12,
            "A28 nearest equidistant station resolves by ID");
        field_one.asteroids().clear();
        field_two.asteroids().clear();
        field_one.enable_station_asteroid_fields(true);
        field_two.enable_station_asteroid_fields(true);
        field_one.step(sim::constants::fixed_time_step,{});
        field_two.step(sim::constants::fixed_time_step,{});
        expect(!field_one.asteroids().empty() && field_one.asteroids().size() == field_two.asteroids().size(),
            "A28 both profiles refill on the same boundary");
        for (std::size_t n = 0; n < field_one.asteroids().size(); ++n) {
            const auto& left = field_one.asteroids()[n];
            const auto& right = field_two.asteroids()[n];
            expect(left.id == right.id && (left.body.position - right.body.position).length() < 1e-8 &&
                (left.body.position - field_one.find_station(14)->structural_origin()).length() >= 9400 - 1e-8,
                "A28 replenishment shares the same declared anchor and radius");
        }
        const auto check_invalid_placement = [&](auto failure) {
            bool refused = false;
            try { fleet.reset(std::move(failure), 21); } catch (const std::invalid_argument&) { refused = true; }
            expect(refused && fleet.session_generation() == 1 &&
                fleet.find_station(12)->ports.front().occupied_ship == 9, "A28 invalid berth cannot publish");
        };
        auto occupied = docked;
        occupied.spacecraft.back().docking = sim::DockingReference{12,0};
        check_invalid_placement(std::move(occupied));
        auto incompatible = docked;
        incompatible.spacecraft.front().length = 300;
        check_invalid_placement(std::move(incompatible));
        auto missing_port = docked;
        missing_port.spacecraft.front().docking = sim::DockingReference{12,3};
        check_invalid_placement(std::move(missing_port));
        world.reset(example(11, 1e25), 871);
        expect(world.tick() == 0 && world.session_generation() == generation + 1 &&
            !world.find_spacecraft(9) && world.find_spacecraft(11), "new profile replaces all indices once");
    });
}
