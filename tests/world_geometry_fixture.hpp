#pragma once

#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace sim {

// Управляемые изменения между тиками для регрессий, не публичные команды игры.
struct WorldGeometryFixture {
    static RigidBody2D reference_flight(const Simulation& world, const FlightRead& ship, double dt) {
        RigidBody2D body = ship.body;
        body.clear_accumulators();
        const auto start = world.gravity_acceleration_for_system_at_time(ship.current_system_id,
            body.position, world.time());
        const auto end = world.gravity_acceleration_for_system_at_time(ship.current_system_id,
            Simulation::predicted_position(body, dt, start), world.time() + dt);
        body.integrate_velocity_verlet(dt, start, end);
        return body;
    }

    static void resolve_contacts(Simulation& world) {
        world.resolve_collisions();
    }

    static void damage(Simulation& world, std::uint32_t id, double amount) {
        world.apply_damage(world.world_entities().resolve(id), amount, {});
    }


    // Переходная точка только для физических тестов, выполняющих перестройку между фазами.
    static SpacecraftWrite* find_ship_for_setup(Simulation& world, std::uint32_t id) {
        return world.find_spacecraft_mutable(id);
    }

    static SpacecraftWrite& active_ship_for_setup(Simulation& world) {
        return world.active_spacecraft_mutable();
    }

    static OrbitalStationWrite& station_for_setup(Simulation& world, std::uint32_t id) {
        auto* station = world.find_station_mutable(id);
        if (!station) throw std::invalid_argument("fixture: unknown station");
        return *station;
    }

    static void set_station_orbit_parent(Simulation& world, std::uint32_t station_id, std::uint32_t body_id) {
        const auto* station = world.find_station(station_id);
        const auto* system = station ? world.find_star_system(station->current_system_id) : nullptr;
        if (!system || !find_celestial_body(*system, body_id)) {
            throw std::invalid_argument("fixture: invalid station orbital parent");
        }
        auto& entities = world.world_entities();
        entities.get<StationOrbit>(entities.resolve(station_id)).parent = entities.resolve(body_id);
    }

    static void admit_test_transit(Simulation& world, std::uint32_t id) {
        auto* ship = world.find_spacecraft_mutable(id);
        if (!ship || ship->docked()) throw std::invalid_argument("fixture: invalid test traveler");
        ship->enter_transit(std::numeric_limits<std::uint64_t>::max());
        ship->warp_drive.execution.state = WarpState::Transit;
    }

    static void equip_engines(Simulation& world, std::uint32_t ship, std::vector<Engine> engines) {
        if (!world.find_spacecraft(ship)) throw std::invalid_argument("fixture: unknown spacecraft");
        replace_engines(world.world_entities(), world.world_entities().resolve(ship), std::move(engines));
    }

    static void set_cargo_capacity_for_setup(Simulation& world, std::uint32_t id, std::uint64_t capacity) {
        auto& entities = world.world_entities();
        const auto root = entities.resolve(id);
        auto& holds = entities.get<AssemblyResources>(root).holds;
        if (holds.empty()) {
            auto* mounts = entities.try_get<MountedModules>(root);
            if (!mounts) mounts = &entities.emplace<MountedModules>(root);
            const auto part = entities.create_module();
            mounts->children.push_back(part);
            entities.emplace<Location>(part, Location{Contained{root}});
            entities.emplace<CargoHold>(part);
            holds.push_back({part, {}});
        }
        if (holds.size() != 1) throw std::invalid_argument("fixture: expected one hold");
        entities.get<CargoHold>(holds.front().entity).cargo_capacity_lots = capacity;
        refresh_assembly(entities, root);
    }

    static void set_radar_for_setup(Simulation& world, std::uint32_t id, double range) {
        auto& entities = world.world_entities();
        entities.get<Sensors>(entities.resolve(id)).radar_range = range;
    }

    static void clear_asteroids(Simulation& world, std::optional<std::uint32_t> system = {}) {
        if (system && !world.find_star_system(*system))
            throw std::invalid_argument("fixture: unknown asteroid system");
        world.asteroid_list.erase_if(world.world_entities(), [&](const auto& rock) {
            return !system || rock.current_system_id == *system;
        });
    }

    static void insert_asteroid(Simulation& world, Asteroid rock) {
        const auto id = rock.id;
        if (!id || id == std::numeric_limits<std::uint32_t>::max() ||
            !world.find_star_system(rock.current_system_id) || occupied(world, id))
            throw std::invalid_argument("fixture: invalid asteroid identity");
        world.asteroid_list.insert(world.world_entities(), std::move(rock));
        world.next_entity_id = std::max(world.next_entity_id, id + 1);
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
        static bool occupied(const Simulation& world, std::uint32_t id) {
            for (const auto& galaxy : world.universe_state.galaxies) {
                if (galaxy.id == id) return true;
                for (const auto& system : galaxy.star_systems) {
                    if (system.id == id || find_celestial_body(system, id)) return true;
                }
            }
            return world.find_beacon(id) || world.find_spacecraft(id) || world.find_station(id) ||
                world.find_asteroid(id) || world.route_graph().find_node(id) ||
                std::ranges::find(world.route_graph().edges(), id, &RouteEdge::gate_id) !=
                    world.route_graph().edges().end() ||
                world.world_entities().resolve(id) != ecs::null_entity;
        }

        static bool finite(Vec2 vector) {
            return std::isfinite(vector.x) && std::isfinite(vector.y);
        }

        static AsteroidWrite& located_asteroid(Simulation& world, std::uint32_t system, std::uint32_t id) {
            auto* found = world.asteroid_list.find(world.world_entities().resolve(id));
            if (!found || found->current_system_id != system)
                throw std::invalid_argument("fixture: asteroid is not in the requested system");
            return *found;
        }

        static BeaconWrite& located_beacon(Simulation& world, std::uint32_t id) {
            const auto found = world.world_lookup.beacons.find(id);
            if (found == world.world_lookup.beacons.end()) {
                throw std::invalid_argument("fixture: unknown beacon");
            }
            const auto& position = found->second;
            return world.universe_state.galaxies.at(position.system.galaxy)
                .star_systems.at(position.system.system).navigation_beacons[position.beacon];
        }
};

} // namespace sim
