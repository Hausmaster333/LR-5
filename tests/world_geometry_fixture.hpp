#pragma once

#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sim {

// Управляемые изменения между тиками для регрессий, не публичные команды игры.
struct WorldGeometryFixture {

    static std::vector<Asteroid>& rocks(Simulation& world) {
        return world.asteroid_list;
    }
    static void set_body_radius(Simulation& world, std::uint32_t system_id, std::uint32_t body_id, double radius) {
        auto* system = world.find_star_system_mutable(system_id);
        auto* body = system ? find_celestial_body(*system, body_id) : nullptr;
        if (!body || !std::isfinite(radius) || radius <= 0.0) {
            throw std::invalid_argument("fixture: invalid body radius");
        }
        body->radius = radius;
    }

    static void set_beacon_position(Simulation& world, std::uint32_t id, Vec2 position) {
        if (!std::isfinite(position.x) || !std::isfinite(position.y)) {
            throw std::invalid_argument("fixture: invalid beacon position");
        }
        auto& beacon = located_beacon(world, id);
        beacon.body.position = beacon.previous_position = position;
    }

    static void set_beacon_exit_radius(Simulation& world, std::uint32_t id, double radius) {
        auto& beacon = located_beacon(world, id);
        if (!std::isfinite(radius) || radius < 0.0 || radius > beacon.activation_radius) {
            throw std::invalid_argument("fixture: invalid beacon exit radius");
        }
        beacon.safe_exit_radius = radius;
    }

    static void set_edge_cost(Simulation& world, graph::EdgeId id, double seconds,
        std::optional<double> energy = {}) {
        auto& graph = world.universe_state.navigation_network.route_graph;
        auto edge = std::ranges::find(graph.route_edges, id, &RouteEdge::id);
        if (edge == graph.route_edges.end() || !travel::valid_quantity(seconds) ||
            (energy && !travel::valid_quantity(*energy))) {
            throw std::invalid_argument("fixture: invalid edge costs");
        }
        edge->estimated_time = seconds;
        if (energy) edge->travel_use.energy_j = *energy;
        ++graph.graph_revision;
    }

    private:
        static NavigationBeacon& located_beacon(Simulation& world, std::uint32_t id) {
            const auto found = world.world_lookup.beacons.find(id);
            if (found == world.world_lookup.beacons.end()) {
                throw std::invalid_argument("fixture: unknown beacon");
            }
            const auto& position = found->second;
            return world.universe_state.galaxies.at(position.system.galaxy)
                .star_systems.at(position.system.system).navigation_beacons.at(position.beacon);
        }
};

} // namespace sim
