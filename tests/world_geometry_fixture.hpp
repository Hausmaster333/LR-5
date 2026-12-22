#pragma once

#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sim {

// Управляемые изменения между тиками для регрессий, не публичные команды игры.
struct WorldGeometryFixture {

    // Переходная точка только для физических тестов, выполняющих перестройку между фазами.
    static Spacecraft* find_ship_for_setup(Simulation& world, std::uint32_t id) {
        return world.find_spacecraft_mutable(id);
    }

    static Spacecraft& active_ship_for_setup(Simulation& world) {
        return world.active_spacecraft_mutable();
    }

    static OrbitalStation& station_for_setup(Simulation& world, std::uint32_t id) {
        auto* station = world.find_station_mutable(id);
        if (!station) throw std::invalid_argument("fixture: unknown station");
        return *station;
    }

    static void clear_asteroids(Simulation& world, std::optional<std::uint32_t> system = {}) {
        if (!system) world.asteroid_list.clear();
        else {
            if (!world.find_star_system(*system)) throw std::invalid_argument("fixture: unknown asteroid system");
            std::erase_if(world.asteroid_list, [&](const Asteroid& rock) {
                return rock.current_system_id == *system;
            });
        }
    }

    static void insert_asteroid(Simulation& world, Asteroid rock) {
        if (!rock.id || !world.find_star_system(rock.current_system_id) ||
            std::ranges::any_of(world.asteroid_list, [&](const Asteroid& other) { return other.id == rock.id; }))
            throw std::invalid_argument("fixture: invalid asteroid identity");
        world.asteroid_list.push_back(std::move(rock));
    }

    static void place_asteroid(Simulation& world, std::uint32_t system, std::uint32_t id,
        Vec2 position, std::optional<Vec2> velocity = {}) {
        if (!finite(position) || (velocity && !finite(*velocity)))
            throw std::invalid_argument("fixture: invalid asteroid pose");
        auto& rock = located_asteroid(world, system, id);
        rock.body.position = rock.previous_position = position;
        if (velocity) rock.body.velocity = *velocity;
    }

    // Намеренно оставляет положение и массу для контрольной сцены без контакта.
    static void suppress_asteroid_contact(Simulation& world, std::uint32_t system, std::uint32_t id) {
        located_asteroid(world, system, id).radius = 0.0;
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
        static bool finite(Vec2 vector) {
            return std::isfinite(vector.x) && std::isfinite(vector.y);
        }

        static Asteroid& located_asteroid(Simulation& world, std::uint32_t system, std::uint32_t id) {
            const auto found = std::ranges::find(world.asteroid_list, id, &Asteroid::id);
            if (found == world.asteroid_list.end() || found->current_system_id != system)
                throw std::invalid_argument("fixture: asteroid is not in the requested system");
            return *found;
        }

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
