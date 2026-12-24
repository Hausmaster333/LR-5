#include "world_geometry_fixture.hpp"
#include "graph_test_support.hpp"
#include <sim/simulation.hpp>
#include <worldgen/world.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string_view>
#include <type_traits>
#include <utility>

static_assert(std::is_same_v<decltype(std::declval<sim::Simulation&>().find_station(0)),
    const sim::OrbitalStationRead*>);

static_assert(std::is_same_v<decltype(std::declval<sim::Simulation&>().find_spacecraft(0)),
    const sim::SpacecraftRead*>);
static_assert(std::is_same_v<decltype(std::declval<sim::Simulation&>().active_spacecraft()),
    const sim::SpacecraftRead&>);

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

void require_mass_properties(const sim::SpacecraftRead& ship) {
    graph_tests::expect(ship.body.mass == ship.total_mass() &&
        ship.body.inertia == ship.moment_of_inertia() &&
        std::isfinite(ship.body.mass) && std::isfinite(ship.body.inertia),
        "published hull mass and inertia include current fuel and ammunition");
}

void check_weapons_and_mass() {
    using graph_tests::expect;
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double inf = std::numeric_limits<double>::infinity();
    auto profile = example(30, 1e17);
    auto& ship = profile.spacecraft.front();
    ship.body.mass = nan;
    ship.body.inertia = 0.0;
    ship.engines.emplace_back().maximum_thrust = 1000.0;
    ship.engines.back().specific_impulse = 300.0;
    ship.turrets.emplace_back();
    ship.railgun_ammo = 2;
    sim::Simulation world(profile);
    require_mass_properties(world.active_spacecraft());

    expect(world.try_fire(sim::WeaponType::StandardMissile).success && world.missiles().size() == 1,
        "standard missile launches");
    require_mass_properties(world.active_spacecraft());
    const auto missile_fuel = world.missiles().front().fuel_mass;
    sim::ControlState controls;
    controls.central_engine = true;
    const auto fuel = world.active_spacecraft().fuel_mass;
    world.step(sim::constants::fixed_time_step * 1.5, controls);
    expect(world.active_spacecraft().fuel_mass < fuel, "thrust burns fuel");
    require_mass_properties(world.active_spacecraft());
    expect(world.missiles().size() == 1, "missile continues its flight");
    const auto& missile = world.missiles().front();
    expect(missile.fuel_mass < missile_fuel && missile.body.mass == missile.total_mass() &&
        missile.body.inertia == 0.5 * missile.dry_mass *
            missile.collision_radius * missile.collision_radius,
        "central point fuel reduces missile mass without changing the dry hull inertia");
    const auto check_invalid = [&](const auto& change, std::string_view field) {
        auto candidate = profile;
        auto second = ship;
        second.id = 31;
        change(second);
        candidate.spacecraft.push_back(second);
        bool refused = false;
        try {
            world.reset(std::move(candidate), 17);
        } catch (const std::invalid_argument& error) {
            const std::string_view message = error.what();
            refused = message.find("spacecraft 31") != message.npos &&
                message.find(field) != message.npos;
        }
        expect(refused && world.session_generation() == 1 && world.tick() == 1 &&
            world.missiles().size() == 1 && !world.find_spacecraft(31) &&
            world.active_spacecraft().standard_ammo == ship.standard_ammo - 1,
            "invalid second hull identifies its field and preserves the live world");
    };
    for (const auto spec : {&sim::Spacecraft::standard_missile, &sim::Spacecraft::homing_missile}) {
        const auto modify = [&](auto field, double value, std::string_view name) {
            check_invalid([&](auto& hull) { (hull.*spec).*field = value; }, name);
        };
        modify(&sim::MissileSpecification::wet_mass, inf, "wet_mass");
        modify(&sim::MissileSpecification::fuel_mass, nan, "fuel_mass");
        modify(&sim::MissileSpecification::fuel_mass, ship.standard_missile.wet_mass, "fuel_mass");
        modify(&sim::MissileSpecification::maximum_thrust, 0.0, "maximum_thrust");
        modify(&sim::MissileSpecification::specific_impulse, 0.0, "specific_impulse");
        modify(&sim::MissileSpecification::collision_radius, 0.0, "collision_radius");
        modify(&sim::MissileSpecification::lifetime, -1.0, "lifetime");
        modify(&sim::MissileSpecification::seeker_range, nan, "seeker_range");
        modify(&sim::MissileSpecification::turn_rate, inf, "turn_rate");
        modify(&sim::MissileSpecification::collision_radius, 1e200, "inertia");
    }
    check_invalid([&](auto& hull) { hull.turrets[0].reload_timer = inf; }, "reload_timer");
    check_invalid([](auto& hull) { hull.turrets[0].muzzle_flash_timer = 3.0; }, "muzzle_flash_timer");
    check_invalid([&](auto& hull) { hull.turrets[0].local_angle = nan; }, "local_angle");
    check_invalid([&](auto& hull) { hull.turrets[0].desired_local_angle = inf; }, "desired_local_angle");
    check_invalid([](auto& hull) { hull.railgun.projectile_mass = 0.0; }, "projectile_mass");
    check_invalid([](auto& hull) { hull.railgun.projectile_radius = 1e200; }, "projectile_inertia");
    check_invalid([&](auto& hull) { hull.railgun.muzzle_velocity = nan; }, "muzzle_velocity");
    check_invalid([](auto& hull) { hull.railgun.projectile_lifetime = 0.0; }, "projectile_lifetime");
    check_invalid([](auto& hull) { hull.railgun.reload_time = -1.0; }, "reload_time");
    check_invalid([](auto& hull) { hull.length = 1e200; }, "body.inertia");
    check_invalid([](auto& hull) {
        hull.dry_mass = hull.maximum_fuel_mass = std::numeric_limits<double>::max();
    }, "body.mass");
    expect(world.add_civilian_coaster(2, 2e7, 0.0) == 32, "failed reset preserves the next ID");

    ship.standard_ammo = ship.homing_ammo = ship.railgun_ammo = 0;
    ship.standard_missile = {0, 0, 0, 0, 0, 0, 0, 0};
    ship.homing_missile = ship.standard_missile;
    ship.railgun = {0, 0, 0, 0, 0};
    world.reset(profile, 17);
    expect(world.session_generation() == 2, "disabled weapons are accepted on reset");
    require_mass_properties(world.active_spacecraft());

    sim::Asteroid rock;
    rock.id = 31;
    rock.current_system_id = 2;
    sim::WorldGeometryFixture::insert_asteroid(world, rock);
    expect(world.add_civilian_coaster(2, 2e7, 0.0) == 32, "fixture reserves global asteroid ID");
    rock.id = 32;
    bool duplicate = false;
    try {
        sim::WorldGeometryFixture::insert_asteroid(world, rock);
    } catch (const std::invalid_argument&) {
        duplicate = true;
    }
    expect(duplicate && world.asteroids().size() == 1, "fixture rejects a ship ID");
}

void check_orbit_boundaries() {
    using graph_tests::expect;
    using Motion = sim::OrbitalMotionSystem;
    constexpr double mass = 1e17;
    constexpr double pi = sim::constants::pi;
    sim::Orbit orbit;
    orbit.semi_major_axis = 1e8;
    orbit.eccentricity = 0.9;
    const auto before = Motion::orbit_position(orbit, mass, -1e-80);
    const auto after = Motion::orbit_position(orbit, mass, 1e-80);
    const auto origin_velocity = Motion::orbit_velocity(orbit, mass, 0.0);
    expect(after.x == before.x && after.y == -before.y &&
        std::abs(after.y / 1e-80 - origin_velocity.y) < 1e-12,
        "tiny signed phases cross periapsis with the expected tangent");
    const double mean_motion = std::sqrt(sim::constants::gravitational_constant *
        mass / std::pow(orbit.semi_major_axis, 3.0));
    for (double sign : {-1.0, 1.0}) {
        const double half_period = sign * pi / mean_motion;
        const auto apoapsis = Motion::orbit_position(orbit, mass, half_period);
        const auto period = Motion::orbit_position(orbit, mass, 2.0 * half_period);
        expect((apoapsis - sim::Vec2{-1.9e8, 0}).length() < 1e-6 &&
            (period - sim::Vec2{1e7, 0}).length() < 1e-6,
            "both phase boundaries and one period agree with the apsides");
    }
    auto profile = example(30, mass);
    auto& system = profile.universe.galaxies.front().star_systems.front();
    sim::CelestialBody planet;
    planet.id = 4;
    planet.parent_body_id = 3;
    planet.type = sim::CelestialBodyType::Planet;
    planet.mass = 1e12;
    planet.radius = 2;
    planet.orbit = orbit;
    system.celestial_bodies.push_back(planet);
    sim::Simulation world(std::move(profile));
    world.step(1e-80, {});
    expect(world.time() == 1e-80 && world.gravity_source(2, 4)->position.y == after.y,
        "small step publishes the live elliptic body");

    orbit.semi_major_axis = 1e19;
    orbit.eccentricity = std::nextafter(1.0, 0.0);
    orbit.initial_true_anomaly = 1.5;
    expect(std::abs(Motion::orbit_position(orbit, mass, 0.0).length() - 2073.75446168) < 1e-8 &&
        std::abs(Motion::orbit_velocity(orbit, mass, 0.0).length() - 80.230443507) < 1e-8,
        "tight orbit agrees with independent radius and speed");
    const double parameter = orbit.semi_major_axis * (1.0 - orbit.eccentricity) *
        (1.0 + orbit.eccentricity);
    const double speed_scale = std::sqrt(sim::constants::gravitational_constant * mass / parameter);
    for (double angle : {-pi, pi}) {
        orbit.initial_true_anomaly = angle;
        const sim::Vec2 velocity{-speed_scale * std::sin(angle),
            -speed_scale * (1.0 - orbit.eccentricity)};
        expect((Motion::orbit_velocity(orbit, mass, 0.0) - velocity).length() <
            1e-12 * velocity.length(), "tight orbit retains velocity at either apoapsis boundary");
    }

    auto manual = example(30, 1e29);
    manual.universe.galaxies.front().star_systems.front().celestial_bodies.front().radius = 100;
    sim::OrbitalStation station;
    station.id = 31;
    station.current_system_id = 2;
    station.orbit_parent_body_id = 3;
    station.body.position = {1e7, 1e7};
    station.target_orbit.semi_major_axis = 1e5;
    station.target_orbit.eccentricity = 0.51;
    station.target_orbit.epoch = std::numeric_limits<double>::max();
    manual.stations.push_back(station);
    sim::Simulation manual_world(std::move(manual));
    expect(!manual_world.toggle_stationkeeping(31) && !manual_world.stationkeeping_enabled(31) &&
        (manual_world.find_station(31)->body.position - station.body.position).length() == 0,
        "manual station rejects uncomputable phase without changing pose or control");
    bool refused = false;
    try {
        Motion::orbit_velocity(station.target_orbit, 1e29, -station.target_orbit.epoch);
    } catch (const std::domain_error&) {
        refused = true;
    }
    expect(refused, "nonfinite difference between finite epochs is rejected");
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
    auto& graph = d.universe.navigation_network;
    graph.add_node({20,6});
    graph.add_node({21,13});
    sim::RouteEdge gate;
    gate.from_node_id = 20;
    gate.to_node_id = 21;
    gate.departure_gate_id = 22;
    gate.arrival_gate_id = 23;
    gate.estimated_time = .25;
    gate.type = sim::RouteEdgeType::Interstellar;
    gate.travel_use.energy_j = 12;
    gate.travel_use.fuel_kg = 7;
    graph.add_edge(gate);
    sim::Simulation world(std::move(d));
    require_mass_properties(world.active_spacecraft());
    const auto energy = world.active_spacecraft().warp_energy_j;
    const auto fuel = world.active_spacecraft().fuel_mass;
    const auto route = world.preview_warp_routes_to_beacon(13);
    expect(route.success && world.start_warp_route(route.routes.front()).success, "A26 begin actual physical crossing");
    for (unsigned i = 0; i < 1600; ++i) {
        world.step(sim::constants::fixed_time_step,{});
        const auto& ship = world.active_spacecraft();
        require_mass_properties(ship);
        if (ship.warp_drive.execution.issue == sim::WarpIssue::WaitingExit || ship.current_system_id == 10) break;
    }
    const auto& ship = world.active_spacecraft();
    const auto centre = world.gravity_source(10,11).value();
    const auto* anchor = world.find_beacon(13);
    expect(centre.position.length() > 400'000 &&
        std::abs((anchor->body.position - centre.position).length() - orbital_radius) < 1e-8,
        "A26 endpoint is anchored to the physical centre, not the reference orbit");
    expect(ship.warp_energy_j == energy - 12 && ship.fuel_mass == fuel - 7 && (blocked ?
        !ship.physically_present() && ship.warp_drive.execution.issue == sim::WarpIssue::WaitingExit :
        ship.physically_present_in(10)),
        "A26 exit test uses physical centre consistently on both sides of the hull threshold");
}

}

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        check_weapons_and_mass();
        check_orbit_boundaries();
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
        for (double coordinate : {std::numeric_limits<double>::quiet_NaN(),
                                  std::numeric_limits<double>::infinity(),
                                  -std::numeric_limits<double>::infinity()}) {
            auto bad_pose = example(11, 1e25);
            auto another = bad_pose.spacecraft.front();
            another.id = 12;
            another.body.position.x = coordinate;
            bad_pose.spacecraft.push_back(another);
            invalid(std::move(bad_pose));
        }
        for (int fault : {0, 1, 2}) {
            auto load = example(11, 1e25);
            sim::Engine engine;
            engine.specific_impulse = 100;
            engine.maximum_thrust = fault == 0 ? std::numeric_limits<double>::quiet_NaN() : 1;
            engine.active = fault == 1;
            engine.actual_thrust = fault == 2 ? 1 : 0;
            load.spacecraft.front().engines.push_back(engine);
            invalid(std::move(load));
            sim::Simulation::CivilianLoadout coast;
            coast.engines.push_back(engine);
            const auto prior = world.spacecrafts().size();
            bool refused = false;
            try { world.add_civilian_coaster(2, 2e7, 0, std::move(coast)); }
            catch (const std::invalid_argument&) { refused = true; }
            expect(refused && world.spacecrafts().size() == prior, "bad civilian engine is not published");
        }
        expect(world.add_civilian_coaster(2, 2e7, 0) == 10, "bad loads do not allocate an ID");
        for (const double eccentricity : {0.0, .1, .9, .99, .999, .999999}) {
            for (const double phase : {-2.78, 0.0, 2.78}) {
                sim::Orbit orbit;
                orbit.semi_major_axis = 1e8;
                orbit.eccentricity = eccentricity;
                orbit.initial_true_anomaly = phase;
                constexpr double mass = 1e17;
                const auto pose = sim::OrbitalMotionSystem::orbit_position(orbit, mass, 0);
                const auto radius = orbit.semi_major_axis * (1-eccentricity)*(1+eccentricity) /
                    (1+eccentricity*std::cos(phase));
                const auto reference = sim::Vec2{std::cos(phase),std::sin(phase)} * radius;
                expect((pose-reference).length() < 1e-7 + 1e-10*radius, "ellipse fixed-epoch polar oracle");
            }
        }
        // Эталон на длинном double: бисекция от −π до π без шага Ньютона.
        for (const double eccentricity : {0.0, .1, .9, .99, .999, .999999}) {
            for (const double initial_phase : {-2.78, 0.0, 2.78}) {
                sim::Orbit orbit;
                orbit.semi_major_axis = 1e8;
                orbit.eccentricity = eccentricity;
                orbit.initial_true_anomaly = initial_phase;
                orbit.epoch = 9.0;
                constexpr double mass = 1e17;
                constexpr long double pi = 3.14159265358979323846264338327950L;
                const long double e = eccentricity;
                const long double a = orbit.semi_major_axis;
                const auto n = std::sqrt(static_cast<long double>(sim::constants::gravitational_constant) * mass / (a*a*a));
                const auto epoch_e = std::atan2(std::sqrt(1-e*e)*std::sin(static_cast<long double>(initial_phase)),
                    e+std::cos(static_cast<long double>(initial_phase)));
                for (const long double span : {-2.1L*pi, -0.01L, 0.0L, 1e-10L, 0.9L, pi, 5*pi}) {
                    const double time = orbit.epoch+static_cast<double>(span/n);
                    const auto mean = std::remainder(epoch_e-e*std::sin(epoch_e)+n*(time-orbit.epoch), 2*pi);
                    auto lo = -pi;
                    auto hi = pi;
                    for (int j=0;j<90;++j) {
                        const auto mid = (lo+hi)/2;
                        if (mid-e*std::sin(mid)<mean) lo=mid;
                        else hi=mid;
                    }
                    const auto anomaly = (lo+hi)/2;
                    const auto q = std::sqrt(1-e*e);
                    const auto rate = n/(1-e*std::cos(anomaly));
                    const sim::Vec2 expected{
                        static_cast<double>(a*(std::cos(anomaly)-e)),
                        static_cast<double>(a*q*std::sin(anomaly))
                    };
                    const sim::Vec2 velocity{
                        static_cast<double>(-a*std::sin(anomaly)*rate),
                        static_cast<double>(a*q*std::cos(anomaly)*rate)
                    };
                    expect((sim::OrbitalMotionSystem::orbit_position(orbit,mass,time)-expected).length() <
                        0.01 + 2e-10*expected.length(), "independent ellipse position across phases");
                    expect((sim::OrbitalMotionSystem::orbit_velocity(orbit,mass,time)-velocity).length() <
                        1e-6 + 2e-8*velocity.length(), "independent ellipse velocity across phases");
                }
            }
        }
        auto manual = example(11, 1e25);
        sim::OrbitalStation quiet;
        quiet.id = 13;
        quiet.current_system_id = 2;
        quiet.orbit_parent_body_id = 3;
        quiet.body.position = {1e8, 0};
        quiet.stationkeeping_fuel_mass = 0;
        manual.stations.push_back(quiet);
        auto invalid_target = manual;
        invalid_target.stations.front().stationkeeping_enabled = true;
        invalid(invalid_target);
        sim::Simulation no_target(manual);
        expect(!no_target.toggle_stationkeeping(13) && !no_target.stationkeeping_enabled(13) &&
            no_target.find_station(13)->body.position.x == 1e8, "manual pose without target rejects only enable");
        manual.stations.front().target_orbit.semi_major_axis = 2e8;
        sim::Simulation manual_valid(manual);
        expect(manual_valid.toggle_stationkeeping(13) && manual_valid.find_station(13)->body.position.x == 1e8,
            "valid target enables holding without teleporting the manual start");
        auto invalid_duration = example(11,1e25);
        invalid_duration.spacecraft.front().warp_drive.opening_duration = std::numeric_limits<double>::max();
        invalid(std::move(invalid_duration));
        for (auto phase : {sim::WarpState::Preparing, sim::WarpState::Opening, sim::WarpState::Transit,
                           sim::WarpState::Exiting, sim::WarpState::Cooldown}) {
            auto interrupted = example(11, 1e25);
            interrupted.spacecraft.front().warp_drive.state = phase;
            interrupted.spacecraft.front().warp_drive.transit_id = 7;
            bool refused = false;
            try {
                sim::Simulation fresh(interrupted);
            } catch (const std::invalid_argument& error) {
                refused = std::string_view(error.what()).find("invalid starting warp state") != std::string_view::npos;
            }
            expect(refused, "fresh constructor refuses a saved flight phase without its scheduled event");
            invalid(std::move(interrupted));
        }
        auto canonical = example(11, 1e25);
        sim::OrbitalStation berth;
        berth.id = 13;
        berth.current_system_id = 2;
        berth.orbit_parent_body_id = 3;
        berth.body.position = {1e8,0};
        berth.ports.push_back({});
        canonical.stations.push_back(berth);
        canonical.initial_docking.push_back({11,13,0});
        sim::Simulation berthed(canonical);
        expect(berthed.active_spacecraft().docking == sim::DockingReference{13,0} &&
            berthed.stations().front().ports.front().occupied_ship == 11, "port zero derives both live links");
        canonical.initial_docking.push_back({11,13,0});
        invalid(std::move(canonical));
        auto ghost_reservation = example(11, 1e25);
        ghost_reservation.spacecraft.front().warp_drive.phase_ticks = 17;
        invalid(std::move(ghost_reservation));
        auto tuned_drive = example(11, 1e25);
        tuned_drive.spacecraft.front().warp_drive.preparation_duration = 0.25;
        sim::Simulation configured(tuned_drive);
        expect(configured.active_spacecraft().warp_drive.execution.preparation_duration == 0.25,
            "a legitimate idle drive still retains its timing configuration");
        auto anchored = example(11, 1e25);
        sim::Asteroid rock;
        rock.id = 31;
        rock.current_system_id = 2;
        rock.orbit_parent_body_id = 3;
        rock.body.position = {2e7,0};
        anchored.asteroids.push_back(rock);
        invalid(anchored);
        anchored.asteroids.front().orbital_anchor = {2e7,0};
        auto invalid_parent = anchored;
        auto second_rock = rock;
        second_rock.id = 32;
        second_rock.motion = sim::AsteroidMotion::Inertial;
        second_rock.orbit_parent_body_id = rock.id;
        invalid_parent.asteroids.push_back(second_rock);
        invalid(std::move(invalid_parent));
        sim::Simulation orbital_rock(anchored);
        expect(orbital_rock.asteroids().front().body.position.x == 2e7 &&
            orbital_rock.asteroids().front().body.velocity.y > 0.0, "static rock starts at its declared anchor");
        orbital_rock.step(sim::constants::fixed_time_step / 2.0, {});
        expect(std::isfinite(orbital_rock.asteroids().front().body.position.x) &&
            orbital_rock.asteroids().front().body.position.y > 0.0, "static rock advances on a fractional step");
        auto near_limit = example(std::numeric_limits<std::uint32_t>::max() - 2, 1e25);
        sim::Simulation limited(near_limit);
        const auto last_id = limited.add_civilian_coaster(2, 1e7, 0.1);
        expect(last_id == std::numeric_limits<std::uint32_t>::max() - 1, "last valid game entity ID");
        bool exhausted = false;
        try {
            limited.add_civilian_coaster(2, 1e7, 0.2);
        } catch (const std::overflow_error&) {
            exhausted = true;
        }
        expect(exhausted && limited.spacecrafts().size() == 2, "exhaustion cannot wrap or publish a partial ship");
        auto two_free = example(std::numeric_limits<std::uint32_t>::max() - 3, 1e25);
        sim::Simulation limited_import(two_free);
        worldgen::World too_many_ids;
        too_many_ids.systems = {{{10, {0,0}}, 7, "one system", false}};
        bool import_exhausted = false;
        try {
            limited_import.install_generated_region(too_many_ids);
        } catch (const std::overflow_error&) {
            import_exhausted = true;
        }
        expect(import_exhausted && limited_import.universe().galaxies.size() == 1 &&
            limited_import.route_graph().nodes().empty() &&
            limited_import.add_civilian_coaster(2, 1e7, 0.1) == std::numeric_limits<std::uint32_t>::max() - 2,
            "rejected import does not publish an index or consume staged IDs");


        auto telemetry_case = example(11, 1e25);
        auto other_pilot = telemetry_case.spacecraft.front();
        other_pilot.id = 12;
        other_pilot.body.position = other_pilot.previous_position = {1e6,0};
        telemetry_case.spacecraft.push_back(other_pilot);
        sim::Simulation telemetry_world(telemetry_case);
        expect(!telemetry_world.telemetry().available(), "new session has no previous-step sample");
        telemetry_world.step(sim::constants::fixed_time_step,{});
        expect(telemetry_world.telemetry().available() && telemetry_world.telemetry().ship_id == 11 &&
            telemetry_world.telemetry().system_id == 2 && telemetry_world.telemetry().sample_time == 0.0,
            "sample owns its pilot, system and left boundary");
        telemetry_world.cycle_active_spacecraft();
        expect(!telemetry_world.telemetry().available(), "switch does not display previous pilot's sample");
        telemetry_world.step(sim::constants::fixed_time_step,{});
        expect(telemetry_world.telemetry().available() && telemetry_world.telemetry().ship_id == 12 &&
            telemetry_world.telemetry().gravity_acceleration.length() > 0.0,
            "the next measured step belongs to the new pilot");

        worldgen::World cross_galaxy;
        cross_galaxy.systems = {{{10, {0, 0}}, 7, "A", false}, {{20, {1, 0}}, 8, "B", false}};
        cross_galaxy.connections = {{10,20,1,true}};
        const auto prior_system_count = world.universe().galaxies.size();
        bool rejected_bridge = false;
        try {
            world.install_generated_region(cross_galaxy);
        } catch (const std::invalid_argument&) {
            rejected_bridge = true;
        }
        expect(rejected_bridge && world.universe().galaxies.size() == prior_system_count &&
            world.route_graph().edges().empty(), "an invalid cross-galaxy import does not publish geometry or edges");

        auto placement = example(11, 1e25);
        sim::OrbitalStation orbiting;
        orbiting.id = 13;
        orbiting.current_system_id = 2;
        orbiting.orbit_parent_body_id = 3;
        placement.stations.push_back(orbiting);
        placement.initial_orbit_stations.push_back(13);
        invalid(placement);
        placement.stations.front().target_orbit.semi_major_axis = 1e8;
        auto unphysical_placement = placement;
        unphysical_placement.stations.front().target_orbit.eccentricity = std::numeric_limits<double>::quiet_NaN();
        invalid(unphysical_placement);
        unphysical_placement.stations.front().target_orbit.eccentricity = 0.9999;
        invalid(unphysical_placement);
        auto repeated_placement = placement;
        repeated_placement.initial_orbit_stations.push_back(13);
        invalid(std::move(repeated_placement));
        sim::Simulation proper_station(placement);
        expect(proper_station.stations().front().structural_origin().length() == 1e8,
            "valid orbital placement is measured at the structure origin");
        placement.initial_orbit_stations.clear();
        placement.stations.front().body.position = {1e8,0};
        placement.initial_field_stations.push_back(13);
        auto& field_configuration = placement.universe.galaxies.front().star_systems.front().asteroid_field;
        field_configuration.target_population = field_configuration.maximum_population = 2;
        rock.motion = sim::AsteroidMotion::Inertial;
        rock.body.position = {2e8,0};
        placement.asteroids.push_back(rock);
        sim::Simulation limited_field(placement);
        expect(limited_field.asteroids().size() == 2, "one distant live asteroid still consumes the system cap");
        auto occluded = placement;
        auto covering = occluded.stations.front();
        covering.id = 14;
        covering.shield_radius = 1e6;
        occluded.stations.push_back(covering);
        sim::Simulation covered_field(occluded);
        expect(covered_field.asteroids().size() == 1, "failed sampled positions never publish inside a neighbouring shield");
        covered_field.enable_station_asteroid_fields(true);
        covered_field.step(sim::constants::fixed_time_step,{});
        expect(covered_field.asteroids().size() == 1 &&
            covered_field.add_civilian_coaster(2, 1e7, 0.2) == 32,
            "bounded failed maintenance does not consume an asteroid ID");
        auto invalid_field = placement;
        ++invalid_field.universe.galaxies.front().star_systems.front().asteroid_field.target_population;
        invalid(std::move(invalid_field));
        field_configuration.minimum_spawn_distance = field_configuration.maximum_spawn_distance = 2300.0;
        field_configuration.minimum_radius = field_configuration.maximum_radius = 1000.0;
        invalid(std::move(placement));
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
        require_mass_properties(fleet.active_spacecraft());
        require_mass_properties(*fleet.find_spacecraft(10));
        sim::WorldGeometryFixture::active_ship_for_setup(fleet).set_warp_energy(0);
        sim::WorldGeometryFixture::active_ship_for_setup(fleet).hit_points *= 0.5;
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
        sim::WorldGeometryFixture::clear_asteroids(field_one);
        sim::WorldGeometryFixture::clear_asteroids(field_two);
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
