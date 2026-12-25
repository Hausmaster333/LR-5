#include <sim/world/universe_builder.hpp>
#include <sim/simulation.hpp>
#include <sim/physics/constants.hpp>
#include "graph_test_support.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <array>

namespace {

using graph_tests::expect;
using graph_tests::expect_throws;

sim::UniversePlan example() {
    sim::UniversePlan plan;
    plan.seed = 123;
    plan.galaxies = {{8, "West", sim::Vec2{-5000, 0}, {sim::GalaxyShape::Disk, 200, 1}, 100, 25},
                     {7, "East", sim::Vec2{5000, 0}, {sim::GalaxyShape::Square, 200, 1}, 200, 12}};
    std::istringstream input("id,galaxy,x,y,name\n0,8,2,5,First\n1,8,10,9,Second\n");
    plan.catalog = worldgen::load_catalog(input);
    plan.authored.push_back({{2, {0, 0}}, 7, "Third", false});
    plan.stars.emplace(0, sim::StellarParameters{1.4e30, 7e8});
    return plan;
}

void check_mixed() {
    auto plan = example();
    auto built = sim::build_universe(plan);
    expect(built.origins.size() == 40 && built.origins.at(0).source == sim::SystemSource::Catalog
        && built.origins.at(2).source == sim::SystemSource::Authored
        && built.origins.at(100).source == sim::SystemSource::Generated, "sources preserved");
    const auto& galaxies = built.definition.universe.galaxies;
    const auto& first = galaxies.at(1).star_systems.at(0);
    expect(first.name == "First" && first.interstellar_position_ly.x == 2 && first.interstellar_position_ly.y == 5
        && first.celestial_bodies.at(0).mass == 1.4e30 && built.origins.at(0).custom_star, "catalog with custom star");
    std::ranges::reverse(plan.galaxies);
    std::ranges::reverse(plan.catalog);
    auto again = sim::build_universe(plan);
    std::size_t moons = 0, giants = 0, rocky = 0;
    for (std::size_t g = 0; g < galaxies.size(); ++g) {
        const auto& systems = galaxies[g].star_systems;
        for (std::size_t i = 0; i < systems.size(); ++i) {
            const auto& a = systems[i];
            const auto& b = again.definition.universe.galaxies.at(g).star_systems.at(i);
            expect(a.id == b.id && (a.interstellar_position_ly - b.interstellar_position_ly).length() == 0
                && a.celestial_bodies.size() == b.celestial_bodies.size(), "stable geometry");
            for (std::size_t j = 0; j < i; ++j)
                expect((a.interstellar_position_ly - systems[j].interstellar_position_ly).length() >= 1, "spacing");
            for (std::size_t j = 0; j < a.celestial_bodies.size(); ++j) {
                const auto& body = a.celestial_bodies[j];
                const auto& other = b.celestial_bodies[j];
                expect(body.id == other.id && body.mass == other.mass && body.radius == other.radius
                    && (body.body.position - other.body.position).length() == 0
                    && (body.body.velocity - other.body.velocity).length() == 0, "stable astronomy");
                if (body.type == sim::CelestialBodyType::Planet) {
                    const auto& env = body.environment;
                    expect(env.temperature_k > 0 && env.temperature_k == other.environment.temperature_k &&
                        env.water == other.environment.water && env.clouds == other.environment.clouds &&
                        env.giant == other.environment.giant && env.volcanism == other.environment.volcanism,
                        "stable planetary environment");
                    if (env.giant) {
                        ++giants;
                        expect(env.temperature_k < 210 && env.clouds == 1 && body.radius >= 2.1e7,
                            "cold outer giant with cloud envelope");
                    } else ++rocky;
                }
                if (body.type == sim::CelestialBodyType::Satellite) ++moons;
                if (!body.parent_body_id) continue;
                const auto* parent = sim::find_celestial_body(a, *body.parent_body_id);
                expect(parent && body.orbit.semi_major_axis * (1 - body.orbit.eccentricity)
                    > body.radius + parent->radius, "clear periapsis");
            }
        }
    }
    expect(giants && rocky, "gas and rocky planets coexist");
    expect(moons > 0, "satellites generated");
    sim::Simulation world(std::move(built.definition));
    world.step(sim::constants::fixed_time_step, {});
    expect(!world.active_pilot() && world.find_star_system(built.origins.at(0).system_id)
        && world.route_graph().edges().empty() && world.tick() == 1, "pilotless ECS tick without gates");
}

void check_shapes() {
    for (auto shape : {sim::GalaxyShape::Square, sim::GalaxyShape::Disk,
                       sim::GalaxyShape::Spiral, sim::GalaxyShape::Clusters}) {
        auto plan = example();
        plan.galaxies.front().systems.shape = shape;
        const auto a = sim::build_universe(plan);
        ++plan.seed;
        const auto b = sim::build_universe(plan);
        const auto& system = a.definition.universe.galaxies.at(1).star_systems.back();
        expect((system.interstellar_position_ly -
            b.definition.universe.galaxies.at(1).star_systems.back().interstellar_position_ly).length() > 0,
            "seed affects geometry");
        expect(system.interstellar_position_ly.length() <= (shape == sim::GalaxyShape::Square ? 283 : 200),
            "geometry extent");
        plan.seed--;
        plan.galaxies.front().systems.radius_ly *= 2;
        const auto c = sim::build_universe(plan);
        expect(c.definition.universe.galaxies.at(1).star_systems.back().celestial_bodies.front().mass
            == system.celestial_bodies.front().mass, "layout independent of star stream");
    }
}

void check_centers() {
    auto plan = example();
    plan.galaxies.front().center_ly.reset();
    plan.centers = {sim::GalaxyShape::Square, 10000, 3000};
    const auto a = sim::build_universe(plan);
    std::ranges::reverse(plan.galaxies);
    const auto b = sim::build_universe(plan);
    const auto center = a.definition.universe.galaxies.at(1).universe_position_ly;
    expect((center - sim::Vec2{5000, 0}).length() >= 3000, "spacing around fixed center");
    expect((center - b.definition.universe.galaxies.at(1).universe_position_ly).length() == 0,
        "stable generated center");
    plan.galaxies.back().center_ly = sim::Vec2{5000, 1};
    expect_throws<std::invalid_argument>([&] { sim::build_universe(plan); }, "fixed center conflict");
}

void check_errors() {
    expect_throws<std::invalid_argument>([] { sim::build_universe({}); }, "empty world");
    auto plan = example();
    plan.authored[0].location.id = 0;
    expect_throws<std::invalid_argument>([&] { sim::build_universe(plan); }, "duplicate key");
    plan = example();
    plan.galaxies.front().first_system_key = std::numeric_limits<std::uint32_t>::max();
    expect_throws<std::overflow_error>([&] { sim::build_universe(plan); }, "key overflow");
    plan = example();
    plan.galaxies.front().first_system_key = 0;
    plan.galaxies.front().additional_systems = std::numeric_limits<std::uint32_t>::max();
    expect_throws<std::overflow_error>([&] { sim::build_universe(plan); }, "insufficient runtime IDs");
    plan = example();
    plan.stars[0].radius_m = std::numeric_limits<double>::max();
    expect_throws<std::invalid_argument>([&] { sim::build_universe(plan); }, "impossible stellar volume");
    plan = example();
    plan.stars[0].mass_kg = std::numeric_limits<double>::quiet_NaN();
    expect_throws<std::invalid_argument>([&] { sim::build_universe(plan); }, "invalid mass");
    plan = example();
    plan.galaxies.back().systems.radius_ly = 0.1;
    expect_throws<std::runtime_error>([&] { sim::build_universe(plan); }, "bounded spacing retries");
}

void check_regions_and_orbits() {
    auto plan = example();
    plan.ring_probability = plan.belt_probability = 1;
    auto generated = sim::build_universe(plan);
    plan.ring_probability = plan.belt_probability = 0;
    auto reference = sim::build_universe(plan);
    sim::Simulation world(std::move(generated.definition));
    std::size_t rings = 0;
    for (const auto& galaxy : reference.definition.universe.galaxies) {
        for (const auto& original : galaxy.star_systems) {
            const auto* system = world.find_star_system(original.id);
            expect(system && original.orbital_regions.empty() && !system->orbital_regions.empty(),
                "optional regions survive publication");
            expect(system->celestial_bodies.size() == original.celestial_bodies.size(),
                "regions do not add physical bodies");
            for (const auto& body : original.celestial_bodies) {
                const auto* projected = sim::find_celestial_body(*system, body.id);
                expect(projected && projected->environment.temperature_k == body.environment.temperature_k &&
                    projected->environment.giant == body.environment.giant, "environment survives publication");
            }
            for (const auto& region : system->orbital_regions) {
                const auto* parent = sim::find_celestial_body(original, region.parent_body_id);
                expect(parent && region.inner_radius_m > parent->radius && region.outer_radius_m > region.inner_radius_m,
                    "ordered region outside parent");
                if (region.kind == sim::OrbitalRegionKind::PlanetaryRing) ++rings;
                for (const auto& body : original.celestial_bodies) {
                    if (body.parent_body_id != parent->id) continue;
                    const double low = body.orbit.semi_major_axis * (1 - body.orbit.eccentricity) - body.radius;
                    const double high = body.orbit.semi_major_axis * (1 + body.orbit.eccentricity) + body.radius;
                    expect(high < region.inner_radius_m || low > region.outer_radius_m, "clear child orbit");
                }
            }
        }
    }
    expect(rings > 0, "rings generated");
    sim::OrbitalMotionSystem motion;
    for (double interval : {sim::constants::fixed_time_step, 5.0, 3600.0, 86400.0}) {
        world.step(interval, {});
        for (auto& galaxy : reference.definition.universe.galaxies) {
            for (auto& original : galaxy.star_systems) {
                motion.update(original, world.time());
                const auto* system = world.find_star_system(original.id);
                for (const auto& body : original.celestial_bodies) {
                    const auto* current = sim::find_celestial_body(*system, body.id);
                    expect(current && (current->body.position - body.body.position).length() < 1e-6
                        && (current->body.velocity - body.body.velocity).length() < 1e-9
                        && (current->previous_position - body.previous_position).length() < 1e-6,
                        "cached ECS motion agrees with direct calculation with regions disabled");
                }
            }
        }
    }
    sim::Simulation copy(world);
    expect(copy.active_star_system().orbital_regions.size() == world.active_star_system().orbital_regions.size(),
        "copy keeps regions");
    auto& first = reference.definition.universe.galaxies.front().star_systems.front();
    first.orbital_regions.push_back({sim::OrbitalRegionKind::AsteroidBelt,
        first.celestial_bodies.front().id, 1e12, 1e11});
    expect_throws<std::invalid_argument>([&] { sim::Simulation invalid(reference.definition); }, "reversed edges");
    first.orbital_regions.front().parent_body_id = 0;
    expect_throws<std::invalid_argument>([&] { sim::Simulation invalid(reference.definition); }, "missing parent");
    plan.ring_probability = std::numeric_limits<double>::quiet_NaN();
    expect_throws<std::invalid_argument>([&] { sim::build_universe(plan); }, "invalid chance");
}

void check_scale() {
    using Clock = std::chrono::steady_clock;
    sim::UniversePlan plan;
    plan.galaxies.push_back({1, "Scale", {}, {sim::GalaxyShape::Disk, 1000, 1}, 0, 1000});
    const auto start = Clock::now();
    auto result = sim::build_universe(plan);
    const auto built = Clock::now();
    sim::Simulation world(std::move(result.definition));
    const auto loaded = Clock::now();
    using Ms = std::chrono::duration<double, std::milli>;
    std::array<double, 200> steps{};
    for (auto& sample : steps) {
        const auto before = Clock::now();
        world.step(sim::constants::fixed_time_step, {});
        sample = Ms(Clock::now() - before).count();
    }
    std::ranges::sort(steps);
    expect(result.origins.size() == 1000 && world.tick() == steps.size(), "scale smoke test");
    std::cout << "1000 systems, no agents. Build ms " << Ms(built - start).count()
              << ", load ms " << Ms(loaded - built).count()
              << ", step ms P50 " << steps[99] << ", P95 " << steps[189]
              << ", P99 " << steps[197] << '\n';
}

} // namespace

int main() {
    return graph_tests::run([] {
        check_mixed();
        check_shapes();
        check_centers();
        check_errors();
        check_regions_and_orbits();
        check_scale();
    });
}
