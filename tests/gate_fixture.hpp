#pragma once

#include "world_geometry_fixture.hpp"

#include "support/test_world.hpp"
#include "sim/simulation.hpp"
#include "worldgen/world.hpp"
#include "graph_test_support.hpp"
#include <algorithm>

struct GateFixture {
    sim::Simulation world;
    std::vector<sim::Simulation::GeneratedSystemRef> systems;

    explicit GateFixture(sim::WorldDefinition scene = fixtures::transit_world()) : world(std::move(scene), 871) {
        sim::WorldGeometryFixture::clear_asteroids(world);
        worldgen::World catalog;
        catalog.seed = 871;
        catalog.systems = {
            {{1, {0, 0}}, 1, "Gate A", false}, {{2, {5, 0}}, 1, "Gate B", false}, {{3, {10, 0}}, 1, "Gate C", false}};
        catalog.connections = {{1, 2, 25, true}, {1, 3, 100, true}, {2, 3, 25, true}};
        systems = world.install_generated_region(catalog);
    }

    std::uint32_t add(std::size_t scope, double phase = 0.0) {
        return world.spawn_model(fixtures::circular_placement(world,
            fixtures::civilian_design(world, fixtures::CivilianModelRole::Coaster), systems.at(scope).system_id, 2.5e9, phase));
    }

    sim::Route route(std::uint32_t ship, std::size_t from, std::size_t to) {
        const auto routes =
            world.preview_known_routes_for_ship(ship, systems.at(from).beacon_id, systems.at(to).beacon_id,
                                                world.route_graph(), {24000, 1e9}, sim::RouteCostMode::Fast, {});
        const auto direct =
            std::ranges::find_if(routes.routes, [](const auto &candidate) { return candidate.legs.size() == 1; });
        graph_tests::expect(direct != routes.routes.end(), "direct gate fixture");
        return *direct;
    }

    void step() { world.step(sim::constants::fixed_time_step, {}); }
};
