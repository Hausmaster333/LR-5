#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace sim {

namespace {

bool finite_vector(Vec2 vector) {
    return std::isfinite(vector.x) && std::isfinite(vector.y);
}

bool positive(double value) {
    return std::isfinite(value) && value > 0.0;
}

}

void Simulation::validate_spacecraft_pose(const SpacecraftRead& ship) {
    const auto require = [&](bool ok, const char* field) {
        if (!ok) throw std::invalid_argument("world: spacecraft " + std::to_string(ship.id)
            + " invalid " + field);
    };
    require(finite_vector(ship.body.position), "body.position");
    require(finite_vector(ship.body.velocity), "body.velocity");
    require(std::isfinite(ship.body.angle) && std::isfinite(ship.body.angular_velocity), "body.rotation");
    require(positive(ship.body.mass), "body.mass");
    require(positive(ship.body.inertia), "body.inertia");
}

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
    universe_state = WorldUniverse(world_entities(), std::move(definition.universe));
    world_lookup = build_world_lookup(universe_state);
    register_gates(route_graph());
    if (definition.catalog) prototype_catalog = definition.catalog->snapshot();
    for (auto& rock : definition.asteroids) asteroid_list.insert(world_entities(), std::move(rock));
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
    for (const auto& edge : route_graph().edges()) {
        account(edge.departure_gate_id);
        account(edge.arrival_gate_id);
    }
    for (const auto& station : std::as_const(station_list)) account(station.id);
    for (const auto& rock : asteroid_list) account(rock.id);
    for (const auto& placement : definition.models) {
        if (!placement.id || placement.id == std::numeric_limits<std::uint32_t>::max()) {
            throw std::invalid_argument("world: invalid model instance ID");
        }
        if (std::ranges::any_of(universe_state.galaxies, [&](const auto& galaxy) {
            return galaxy.id == placement.id;
        }) || find_star_system(placement.id) || route_graph().find_node(placement.id)) {
            throw std::invalid_argument("world: duplicate model instance ID");
        }
        publish_model(*prototype_catalog, placement);
        account(placement.id);
    }
    if (largest == std::numeric_limits<std::uint32_t>::max())
        throw std::invalid_argument("world: exhausted entity IDs");
    next_entity_id = largest + 1;
    active_spacecraft_id = definition.active_ship;
    if (active_spacecraft_id) {
        const auto* pilot = active_pilot();
        if (!pilot || !pilot->alive()) throw std::invalid_argument("world: invalid active pilot");
        active_star_system_id = pilot->current_system_id;
    } else if (definition.observer_system) {
        active_star_system_id = *definition.observer_system;
        if (!find_star_system(active_star_system_id)) throw std::invalid_argument("world: invalid observer system");
    } else {
        for (const auto& galaxy : universe_state.galaxies) {
            if (galaxy.star_systems.empty()) continue;
            active_star_system_id = galaxy.star_systems.front().id;
            break;
        }
        if (!active_star_system_id) throw std::invalid_argument("world: no observable system");
    }
    validate_world();
    if (!definition.initial_docking.empty()) {
        for (const auto& placement : definition.initial_docking) {
            const auto context = [&] {
                return "world: spacecraft " + std::to_string(placement.ship) + " station "
                    + std::to_string(placement.station) + " port " + std::to_string(placement.port);
            };
            auto ship = write_flight(placement.ship);
            auto station = write_docking_host(placement.station);
            const auto* carrier = find_spacecraft(placement.station);
            const auto* own_ports = find_docking_host(placement.ship);
            if (!ship || !station || !station->operational() || ship->docked() || ship->current_system_id != station->current_system_id
                || placement.ship == placement.station || (carrier && carrier->docked())
                || (own_ports && std::ranges::any_of(own_ports->ports, [](const auto& slot) { return slot.occupied_ship.has_value(); }))) {
                throw std::invalid_argument(context() + ": invalid starting docking placement");
            }
            const auto port = std::ranges::find(station->ports, placement.port, &DockingPort::id);
            if (port == station->ports.end()) throw std::invalid_argument(context() + ": unknown port");
            if (port->occupied_ship) throw std::invalid_argument(context() + ": occupied by spacecraft "
                + std::to_string(*port->occupied_ship));
            if (!fits_port(ship->read, *port)) throw std::invalid_argument(context() + ": incompatible port");
            ship->docking = DockingReference{station->id, port->id};
            port->occupied_ship = ship->id;
        }
    }
    for (const auto& station : std::as_const(station_list)) {
        // Параметры корпуса и портов проверены при публикации. Здесь уже известны обе стороны стыковки.
        for (const auto& port : station.ports) {
            if (!port.occupied_ship) continue;
            const auto* ship = find_spacecraft(*port.occupied_ship);
            if (!ship || ship->current_system_id != station.current_system_id ||
                ship->docking != DockingReference{station.id, port.id} || !fits_port(*ship, port))
                throw std::invalid_argument("world: station " + std::to_string(station.id) + " port "
                    + std::to_string(port.id) + " inconsistent spacecraft " + std::to_string(*port.occupied_ship));
        }
    }
    for (const auto& ship : std::as_const(spacecraft_list)) {
        if (!ship.docking) continue;
        const auto* station = find_docking_host(ship.docking->station_id);
        if (!station || station->current_system_id != ship.current_system_id ||
            !std::ranges::any_of(station->ports, [&](const DockingPort& port) {
                return port.id == ship.docking->port_id && port.occupied_ship == ship.id;
            }))
            throw std::invalid_argument("world: spacecraft docking reference is not paired with a port");
    }
    circular_pair = std::move(definition.circular_pair);
    validate_circular_pair();
    update_universe();
    for (const auto& galaxy : universe_state.galaxies) {
        for (const auto& system : galaxy.star_systems) {
            for (const auto& body : system.celestial_bodies) {
                if (!finite_vector(body.body.position) || !finite_vector(body.body.velocity)) {
                    throw std::invalid_argument("world: celestial body " + std::to_string(body.id) + " nonfinite orbital pose");
                }
            }
            for (const auto& beacon : system.navigation_beacons) {
                if (!finite_vector(beacon.body.position) || !finite_vector(beacon.body.velocity)) {
                    throw std::invalid_argument("world: beacon " + std::to_string(beacon.id) + " nonfinite orbital pose");
                }
            }
        }
    }
    for (auto& asteroid : asteroid_list) {
        if (asteroid.motion == AsteroidMotion::Static && !sample_static_asteroid(asteroid, 0.0)) {
            throw std::invalid_argument("world: asteroid " + std::to_string(asteroid.id) + " invalid static orbit");
        }
        if (!finite_vector(asteroid.body.position) || !finite_vector(asteroid.body.velocity) ||
            !std::isfinite(asteroid.body.angle) || !std::isfinite(asteroid.body.angular_velocity) ||
            !std::isfinite(asteroid.radius) || asteroid.radius <= 0.0 ||
            !std::isfinite(asteroid.body.mass) || asteroid.body.mass <= 0.0 ||
            !std::isfinite(asteroid.body.inertia) || asteroid.body.inertia <= 0.0) {
            throw std::invalid_argument("world: asteroid " + std::to_string(asteroid.id) + " invalid physical state");
        }
        asteroid.previous_position = asteroid.body.position;
        asteroid.previous_angle = asteroid.body.angle;
    }
    std::set<std::uint32_t> orbital_placements;
    for (auto id : definition.initial_orbit_stations) {
        auto station = write_station(id);
        if (!station) throw std::invalid_argument("world: initial station orbit refers to an unknown station");
        const auto* system = find_star_system(station->current_system_id);
        const auto* parent = find_celestial_body(*system, station->orbit_parent_body_id);
        if (!orbital_placements.insert(id).second) {
            throw std::invalid_argument("world: repeated orbital station placement");
        }
        if (!valid_stationkeeping_target(station->id)) {
            throw std::invalid_argument("world: station " + std::to_string(id) + " invalid start orbit or periapsis");
        }
        // Орбита описывает конструктивный центр. Смещение сборки вычисляется ниже.
        station->center_of_mass_offset = {};
        station->body.position = physical_celestial_position_at(system->id, parent->id, 0.0)
            + OrbitalMotionSystem::orbit_position(station->target_orbit, parent->mass, 0.0);
        station->body.velocity = physical_celestial_velocity_at(system->id, parent->id, 0.0)
            + OrbitalMotionSystem::orbit_velocity(station->target_orbit, parent->mass, 0.0);
        if (!std::isfinite(station->body.position.x) || !std::isfinite(station->body.position.y) ||
            !std::isfinite(station->body.velocity.x) || !std::isfinite(station->body.velocity.y) ||
            !std::isfinite(station->body.inertia)) {
            throw std::invalid_argument("world: station " + std::to_string(id) + " nonfinite orbital placement");
        }
        station->previous_position = station->body.position;
        station->previous_angle = station->body.angle;
    }
    std::set<std::uint32_t> placed_ships;
    for (const auto& placement : definition.beacon_placements) {
        auto ship = write_flight(placement.ship);
        const auto* beacon = find_beacon(placement.beacon);
        const auto* system = find_star_system_for_beacon(placement.beacon);
        if (!ship || !beacon || !system || ship->current_system_id != system->id || ship->docked() ||
            !placed_ships.insert(placement.ship).second) {
            throw std::invalid_argument("world: invalid initial beacon placement");
        }
        ship->body.position = ship->previous_position = beacon->body.position;
        ship->body.velocity = beacon->body.velocity;
    }
    for (const auto& carrier : std::as_const(mobile_hosts)) {
        auto host = write_docking_host(carrier.id);
        update_station_composite_properties(*host, false);
    }
    warp_work.reserve(spacecraft_list.size());
    for (const auto& read : std::as_const(station_list)) {
        if (read.stationkeeping_enabled && !valid_stationkeeping_target(read.id)) {
            throw std::invalid_argument("world: station " + std::to_string(read.id) + " invalid stationkeeping target");
        }
        auto writable = write_station(read.id);
        auto& station = *writable;
        update_station_composite_properties(station, false);
        station.previous_position = station.body.position;
        station.previous_angle = station.body.angle;
        if (!finite_vector(station.body.position) || !finite_vector(station.body.velocity) ||
            !std::isfinite(station.body.mass) || !std::isfinite(station.body.inertia)) {
            throw std::invalid_argument("world: station " + std::to_string(station.id) + " nonfinite composite pose");
        }
    }
    update_docked_ships();
    auto& entities = world_entities();
    for (const auto& ship : std::as_const(spacecraft_list)) {
        validate_spacecraft_pose(ship);
        entities.get<PreviousTransform>(entities.resolve(ship.id)) = {ship.body.position, ship.body.angle};
    }
    for (auto id : definition.initial_field_stations) {
        const auto* station = find_station(id);
        if (!station) throw std::invalid_argument("world: initial field refers to an unknown station");
        if (!asteroid_field_anchors.try_emplace(station->current_system_id, id).second)
            throw std::invalid_argument("world: multiple initial field anchors in one system");
        const auto& system = *find_star_system(station->current_system_id);
        validate_field_profile(*station, system);
        replenish_asteroids(*station, system, random_generator, true);
    }
    if (definition.defer_unobserved_orbits) defer_empty_systems();
    if (!definition.keep_starting_asteroids) {
        asteroid_list.erase_if(world_entities(), [](const auto&) { return true; });
    }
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
