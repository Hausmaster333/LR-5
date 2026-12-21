#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace sim {

Simulation::Simulation(WorldDefinition definition, std::uint32_t seed) {
    load_definition(std::move(definition), seed);
    session_generation_value = 1;
}

void Simulation::reset(WorldDefinition definition, std::uint32_t seed) {
    Simulation candidate(EmptySession{});
    candidate.isolated_coasting = isolated_coasting;
    candidate.replenish_station_fields = replenish_station_fields;
    candidate.load_definition(std::move(definition), seed);
    publish_session(candidate);
}

void Simulation::publish_session(Simulation& candidate) {
    if (session_generation_value == std::numeric_limits<std::uint64_t>::max())
        throw std::overflow_error("simulation session identity exhausted");
    static_assert(std::is_nothrow_move_assignable_v<WorldState>);
    candidate.session_generation_value = session_generation_value + 1;
    static_cast<WorldState&>(*this) = std::move(static_cast<WorldState&>(candidate));
}

void Simulation::load_definition(WorldDefinition definition, std::uint32_t seed) {
    seed_value = seed;
    random_generator.seed(seed);
    universe_state = std::move(definition.universe);
    world_lookup = build_world_lookup(universe_state);
    spacecraft_list = std::move(definition.spacecraft);
    station_list = std::move(definition.stations);
    asteroid_list = std::move(definition.asteroids);
    std::uint32_t largest = 0;
    const auto account = [&](auto id) { largest = std::max(largest, id); };
    for (const auto& galaxy : universe_state.galaxies) {
        account(galaxy.id);
        for (const auto& system : galaxy.star_systems) {
            account(system.id);
            for (const auto& body : system.celestial_bodies) account(body.id);
            for (const auto& beacon : system.navigation_beacons) account(beacon.id);
        }
    }
    for (const auto& node : route_graph().nodes()) account(node.id);
    for (const auto& edge : route_graph().edges()) account(edge.gate_id);
    for (const auto& station : station_list) account(station.id);
    for (const auto& rock : asteroid_list) account(rock.id);
    for (std::size_t n = 0; n < spacecraft_list.size(); ++n) {
        const auto& ship = spacecraft_list[n];
        account(ship.id);
        if (!spacecraft_indices.emplace(ship.id, n).second)
            throw std::invalid_argument("world: duplicate spacecraft ID");
    }
    if (largest == std::numeric_limits<std::uint32_t>::max())
        throw std::invalid_argument("world: exhausted entity IDs");
    next_entity_id = largest + 1;
    active_spacecraft_id = definition.active_ship;
    const auto* pilot = find_spacecraft(active_spacecraft_id);
    if (!pilot || !pilot->alive()) throw std::invalid_argument("world: active spacecraft does not exist or is destroyed");
    active_star_system_id = pilot->current_system_id;
    validate_world();
    for (const auto& station : station_list) {
        std::set<std::size_t> ports;
        for (const auto& port : station.ports) {
            if (!ports.insert(port.id).second) throw std::invalid_argument("world: duplicate port ID");
            if (!port.occupied_ship) continue;
            const auto* ship = find_spacecraft(*port.occupied_ship);
            if (!ship || ship->current_system_id != station.current_system_id ||
                ship->docking != DockingReference{station.id, port.id} || !fits_port(*ship, port))
                throw std::invalid_argument("world: occupied port is not paired with spacecraft");
        }
    }
    for (const auto& ship : spacecraft_list) {
        if (!ship.docking) continue;
        const auto* station = find_station(ship.docking->station_id);
        if (!station || station->current_system_id != ship.current_system_id ||
            !std::ranges::any_of(station->ports, [&](const DockingPort& port) {
                return port.id == ship.docking->port_id && port.occupied_ship == ship.id;
            }))
            throw std::invalid_argument("world: spacecraft docking reference is not paired with a port");
    }
    circular_pair = std::move(definition.circular_pair);
    validate_circular_pair();
    update_universe();
    for (auto id : definition.initial_orbit_stations) {
        auto* station = find_station(id);
        if (!station) throw std::invalid_argument("world: initial station orbit refers to an unknown station");
        const auto* system = find_star_system(station->current_system_id);
        const auto* parent = find_celestial_body(*system, station->orbit_parent_body_id);
        station->body.position = physical_celestial_position_at(system->id, parent->id, 0.0)
            + OrbitalMotionSystem::orbit_position(station->target_orbit, parent->mass, 0.0);
        station->body.velocity = physical_celestial_velocity_at(system->id, parent->id, 0.0)
            + OrbitalMotionSystem::orbit_velocity(station->target_orbit, parent->mass, 0.0);
        station->body.mass = station->base_mass();
        station->body.inertia = station->body.mass *
            (station->width * station->width + station->height * station->height) / 12.0;
        station->previous_position = station->body.position;
    }
    std::set<std::uint32_t> placed_ships;
    for (const auto& placement : definition.beacon_placements) {
        auto* ship = find_spacecraft(placement.ship);
        const auto* beacon = find_beacon(placement.beacon);
        const auto* system = find_star_system_for_beacon(placement.beacon);
        if (!ship || !beacon || !system || ship->current_system_id != system->id || ship->docked() ||
            !placed_ships.insert(placement.ship).second) {
            throw std::invalid_argument("world: invalid initial beacon placement");
        }
        ship->body.position = ship->previous_position = beacon->body.position;
        ship->body.velocity = beacon->body.velocity;
    }
    warp_work.reserve(spacecraft_list.size());
    for (auto& station : station_list) update_station_composite_properties(station, false);
    update_docked_ships();
    for (auto id : definition.initial_field_stations) {
        const auto* station = find_station(id);
        if (!station) throw std::invalid_argument("world: initial field refers to an unknown station");
        if (!asteroid_field_anchors.try_emplace(station->current_system_id, id).second)
            throw std::invalid_argument("world: multiple initial field anchors in one system");
        generate_asteroids_for_system(station->current_system_id, station->structural_origin());
    }
    validate_world();
}

void Simulation::validate_circular_pair() {
    if (!circular_pair) return;
    const auto& pair = *circular_pair;
    const auto* system = find_star_system(pair.system);
    const auto* primary = system ? find_celestial_body(*system, pair.primary) : nullptr;
    const auto* secondary = system ? find_celestial_body(*system, pair.secondary) : nullptr;
    if (!primary || !secondary || primary == secondary || secondary->parent_body_id != primary->id ||
        !std::isfinite(primary->mass) || primary->mass <= 0 ||
        !std::isfinite(secondary->mass) || secondary->mass <= 0 ||
        !std::isfinite(pair.separation) || pair.separation <= primary->radius + secondary->radius ||
        !std::isfinite(pair.phase) || !std::isfinite(pair.epoch))
        throw std::invalid_argument("world: invalid circular pair");
    pair_angular_velocity = std::sqrt(constants::gravitational_constant *
        (primary->mass + secondary->mass) / std::pow(pair.separation, 3.0));
    if (!std::isfinite(pair_angular_velocity) || pair_angular_velocity <= 0)
        throw std::invalid_argument("world: invalid circular pair frequency");
    if (pair.clockwise) pair_angular_velocity = -pair_angular_velocity;
}

} // namespace sim
