#include "sim/simulation.hpp"

#include <algorithm>
#include <stdexcept>

namespace sim {

const StarSystem& Simulation::active_star_system() const {
    if (const StarSystem* system = find_star_system(active_star_system_id)) {
        return *system;
    }

    throw std::logic_error("Активная звёздная система не найдена");
}

const RouteGraph& Simulation::route_graph() const {
    return universe_state.navigation_network.route_graph;
}

const Route* Simulation::active_route() const {
    const WarpDrive& warp = active_spacecraft().warp_drive;
    return warp.active() && warp.route.success ? &warp.route : nullptr;
}

Simulation::WorldLookup Simulation::build_world_lookup(const Universe& universe) {
    WorldLookup lookup;
    for (std::size_t g = 0; g < universe.galaxies.size(); ++g) {
        const auto& galaxy = universe.galaxies[g];
        for (std::size_t s = 0; s < galaxy.star_systems.size(); ++s) {
            const auto& system = galaxy.star_systems[s];
            const SystemPosition position{g, s};
            if (!lookup.systems.try_emplace(system.id, position).second) {
                throw std::invalid_argument("World: duplicate star system ID");
            }
            lookup.orbit_orders.emplace(system.id, OrbitalMotionSystem::build_order(system));
            for (std::size_t b = 0; b < system.navigation_beacons.size(); ++b) {
                if (!lookup.beacons.try_emplace(system.navigation_beacons[b].id,
                    BeaconPosition{position, b}).second) {
                    throw std::invalid_argument("World: duplicate beacon ID");
                }
            }
        }
    }
    const auto& graph = universe.navigation_network.route_graph;
    for (const auto& node : graph.nodes()) {
        if (!lookup.beacons.contains(node.beacon_id)) {
            throw std::invalid_argument("world: route node refers to an unknown beacon");
        }
    }
    std::unordered_map<std::uint32_t, std::pair<std::uint32_t, std::uint32_t>> gate_ends;
    for (const auto& edge : graph.edges()) {
        const auto* from = graph.find_node(edge.from_node_id);
        const auto* to = graph.find_node(edge.to_node_id);
        if (!from || !to || !travel::valid_quantity(edge.estimated_time) ||
            !travel::valid_quantity(edge.distance) || !travel::valid_quantity(edge.distance_light_years) ||
            !travel::valid_quantity(edge.risk) || !travel::valid_quantity(edge.travel_use.fuel_kg) ||
            !travel::valid_quantity(edge.travel_use.energy_j)) {
            throw std::invalid_argument("world: invalid route edge endpoints or quantities");
        }
        const auto& origin = lookup.beacons.at(from->beacon_id).system;
        const auto& destination = lookup.beacons.at(to->beacon_id).system;
        const bool same_galaxy = origin.galaxy == destination.galaxy;
        const bool same_system = same_galaxy && origin.system == destination.system;
        if ((edge.type == RouteEdgeType::Intergalactic && same_galaxy) ||
            (edge.type == RouteEdgeType::Interstellar && (!same_galaxy || same_system)) ||
            (edge.type != RouteEdgeType::Intergalactic && edge.type != RouteEdgeType::Interstellar && !same_system)) {
            throw std::invalid_argument("world: route edge scale disagrees with beacon systems");
        }
        if (edge.gate_id != 0) {
            const auto ends = std::pair{std::min(from->id, to->id), std::max(from->id, to->id)};
            const auto [gate, new_gate] = gate_ends.try_emplace(edge.gate_id, ends);
            if (!new_gate && gate->second != ends) {
                throw std::invalid_argument("world: conflicting endpoints for a shared gate ID");
            }
        }
    }
    return lookup;
}

const StarSystem& Simulation::system_at(SystemPosition position) const {
    return universe_state.galaxies[position.galaxy].star_systems[position.system];
}

const StarSystem* Simulation::find_star_system(std::uint32_t system_id) const {
    const auto found = world_lookup.systems.find(system_id);
    return found == world_lookup.systems.end() ? nullptr : &system_at(found->second);
}

StarSystem* Simulation::find_star_system_mutable(std::uint32_t system_id) {
    const auto found = world_lookup.systems.find(system_id);
    if (found == world_lookup.systems.end()) return nullptr;
    const auto position = found->second;
    return &universe_state.galaxies[position.galaxy].star_systems[position.system];
}

const StarSystem* Simulation::find_star_system_for_beacon(std::uint32_t beacon_id) const {
    const auto found = world_lookup.beacons.find(beacon_id);
    return found == world_lookup.beacons.end() ? nullptr : &system_at(found->second.system);
}

const Galaxy* Simulation::find_galaxy_for_system(std::uint32_t system_id) const {
    const auto found = world_lookup.systems.find(system_id);
    return found == world_lookup.systems.end() ? nullptr : &universe_state.galaxies[found->second.galaxy];
}

const Galaxy* Simulation::find_galaxy_for_beacon(std::uint32_t beacon_id) const {
    const auto found = world_lookup.beacons.find(beacon_id);
    return found == world_lookup.beacons.end() ? nullptr
        : &universe_state.galaxies[found->second.system.galaxy];
}

const NavigationBeacon* Simulation::find_beacon(std::uint32_t beacon_id) const {
    const auto found = world_lookup.beacons.find(beacon_id);
    return found == world_lookup.beacons.end() ? nullptr
        : &system_at(found->second.system).navigation_beacons[found->second.beacon];
}

const NavigationBeacon* Simulation::find_nearest_beacon(
    const Vec2& position,
    double radius
) const {
    const StarSystem& system = active_star_system();

    const NavigationBeacon* best = nullptr;
    double best_distance = radius;

    for (const NavigationBeacon& beacon : system.navigation_beacons) {
        const double distance = (beacon.body.position - position).length();

        if (beacon.jump_available && distance <= best_distance) {
            best = &beacon;
            best_distance = distance;
        }
    }

    return best;
}

const RouteNode* Simulation::route_node_for_beacon(std::uint32_t beacon_id) const {
    return universe_state.navigation_network.route_graph.find_node_by_beacon(beacon_id);
}

bool Simulation::route_is_valid(const Route& route) const {
    if (!route.success || route.beacon_ids.size() < 2
        || route.node_ids.size() != route.beacon_ids.size()
        || route.legs.size() != route.beacon_ids.size() - 1
        || !travel::valid_quantity(route.total_estimated_time)) return false;

    if ((!route.implicit_legs.empty() && route.implicit_legs.size() != route.legs.size())
        || (!route.implicit_legs.empty() && !route.hybrid_profile)) return false;

    for (std::size_t i = 0; i < route.legs.size(); ++i) {
        const auto& leg = route.legs[i];
        const auto* from = route_node_for_beacon(route.beacon_ids[i]);
        const auto* to = route_node_for_beacon(route.beacon_ids[i + 1]);
        const auto* src = find_beacon(route.beacon_ids[i]);
        const auto* dst = find_beacon(route.beacon_ids[i + 1]);
        if (!from || !to || !src || !dst || !src->jump_available || !dst->jump_available ||
            route.node_ids[i] != from->id || route.node_ids[i + 1] != to->id ||
            leg.from.value != from->id || leg.to.value != to->id ||
            !leg.quote.metrics.duration || !travel::valid_quantity(leg.quote.metrics.hazard) ||
            !travel::valid_quantity(leg.quote.cost) ||
            !travel::valid_quantity(leg.quote.metrics.use.energy_j) ||
            !travel::valid_quantity(leg.quote.metrics.use.fuel_kg)) return false;
        if (const auto* implicit = route.implicit_at(i)) {
            if (leg.edge.value != std::numeric_limits<std::uint32_t>::max() ||
                implicit->departure != src->id || implicit->arrival != dst->id) return false;
        } else {
            const auto* edge = route_graph().find_edge(leg.edge);
            if (!edge || edge->from_node_id != from->id || edge->to_node_id != to->id ||
                !travel::TravelModel::estimate(travel_link(*edge), travel_profile(route.cost_mode))) return false;
        }
    }

    return true;
}

void Simulation::update_universe() {
    for (Galaxy& galaxy : universe_state.galaxies) {
        for (StarSystem& system : galaxy.star_systems) {
            const auto& order = world_lookup.orbit_orders.at(system.id);
            if (circular_pair && circular_pair->system == system.id) {
                const BodyOrbitSample samples[] = {
                    sample_pair_body(circular_pair->primary, clock.time()),
                    sample_pair_body(circular_pair->secondary, clock.time())
                };
                orbital_motion.update(system, clock.time(), samples, order);
            } else {
                orbital_motion.update(system, clock.time(), {}, order);
            }
        }
    }
}

Vec2 Simulation::celestial_position_in_system_at(
    const StarSystem& system,
    std::uint32_t body_id,
    double time
) const {
    const CelestialBody* body = find_celestial_body(system, body_id);

    if (!body || !body->parent_body_id) {
        return {};
    }

    const CelestialBody* parent = find_celestial_body(
        system,
        *body->parent_body_id
    );

    if (!parent) {
        return {};
    }

    return celestial_position_in_system_at(system, parent->id, time)
        + OrbitalMotionSystem::orbit_position(body->orbit, parent->mass, time);
}

Vec2 Simulation::celestial_position_at(std::uint32_t body_id, double time) const {
    for (const Galaxy& galaxy : universe_state.galaxies) {
        for (const StarSystem& system : galaxy.star_systems) {
            if (find_celestial_body(system, body_id)) {
                return celestial_position_in_system_at(system, body_id, time);
            }
        }
    }

    return {};
}

Vec2 Simulation::celestial_velocity_in_system_at(
    const StarSystem& system,
    std::uint32_t body_id,
    double time
) const {
    const CelestialBody* body = find_celestial_body(system, body_id);

    if (!body || !body->parent_body_id) {
        return {};
    }

    const CelestialBody* parent = find_celestial_body(
        system,
        *body->parent_body_id
    );

    if (!parent) {
        return {};
    }

    return celestial_velocity_in_system_at(system, parent->id, time)
        + OrbitalMotionSystem::orbit_velocity(body->orbit, parent->mass, time);
}

Vec2 Simulation::celestial_velocity_at(std::uint32_t body_id, double time) const {
    for (const Galaxy& galaxy : universe_state.galaxies) {
        for (const StarSystem& system : galaxy.star_systems) {
            if (find_celestial_body(system, body_id)) {
                return celestial_velocity_in_system_at(system, body_id, time);
            }
        }
    }

    return {};
}

} // namespace sim
