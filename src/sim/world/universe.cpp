#include "sim/simulation.hpp"

#include <algorithm>
#include <stdexcept>

namespace sim {

const WorldSystem& Simulation::active_star_system() const {
    if (const WorldSystem* system = find_star_system(active_star_system_id)) {
        return *system;
    }

    throw std::logic_error("Активная звёздная система не найдена");
}

const NavigationNetwork& Simulation::route_graph() const {
    return universe_state.navigation_network;
}

const Route* Simulation::active_route() const {
    if (!active_spacecraft_id) return nullptr;
    const auto& warp = active_spacecraft().warp_drive;
    return warp.active() && warp.execution.route.success ? &warp.execution.route : nullptr;
}

Simulation::WorldLookup Simulation::build_world_lookup(const WorldUniverse& universe) {
    WorldLookup lookup;
    for (std::size_t g = 0; g < universe.galaxies.size(); ++g) {
        const auto& galaxy = universe.galaxies[g];
        std::vector<spatial::Item> points;
        for (const auto& system : galaxy.star_systems) {
            const auto p = system.interstellar_position_ly;
            points.push_back({system.id, {p.x, p.y}});
        }
        lookup.system_indices.emplace_back(std::move(points));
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
    const auto& graph = universe.navigation_network;
    for (const auto& node : graph.nodes()) {
        if (!lookup.beacons.contains(node.beacon_id)) {
            throw std::invalid_argument("world: route node refers to an unknown beacon");
        }
    }
    std::unordered_map<std::uint32_t, std::uint32_t> gate_sites;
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
        if (edge.departure_gate_id != 0) {
            const auto check_site = [&](std::uint32_t gate, std::uint32_t node) {
                const auto [it, added] = gate_sites.try_emplace(gate, node);
                if (!added && it->second != node)
                    throw std::invalid_argument("world: gate assigned to two locations");
            };
            check_site(edge.departure_gate_id, from->id);
            check_site(edge.arrival_gate_id, to->id);
        }
    }
    return lookup;
}

void Simulation::register_gates(const NavigationNetwork& graph) {
    auto& world = world_entities();
    const auto install = [&](std::uint32_t id, std::uint32_t node, bool intergalactic) {
        const auto anchor = world.resolve(graph.find_node(node)->beacon_id);
        const auto existing = world.resolve(id);
        if (existing != ecs::null_entity) {
            auto* installed = world.try_get<GateInstallation>(existing);
            if (!installed)
                throw std::invalid_argument("world: gate ID conflicts with another object");
            installed->intergalactic |= intergalactic;
            return;
        }
        // Маяк задаёт положение установки. Соединения связывают сами установки.
        const auto gate = world.create(id);
        world.emplace<Location>(gate, Location{Contained{anchor}});
        auto& berths = world.get<BeaconParameters>(anchor).installations;
        world.emplace<GateInstallation>(gate, GateInstallation{1., berths.size(), intergalactic});
        berths.push_back(id);
    };
    for (const auto& edge : graph.edges()) {
        if (!edge.departure_gate_id) continue;
        const bool intergalactic = edge.type == RouteEdgeType::Intergalactic;
        install(edge.departure_gate_id, edge.from_node_id, intergalactic);
        install(edge.arrival_gate_id, edge.to_node_id, intergalactic);
    }
}

bool Simulation::set_gate_integrity(std::uint32_t gate, double integrity) {
    if (!(integrity >= 0 && integrity <= 1)) return false;
    auto& world = world_entities();
    auto* installation = world.try_get<GateInstallation>(world.resolve(gate));
    if (!installation) return false;
    if (installation->integrity != integrity) {
        installation->integrity = integrity;
        ++universe_state.navigation_network.graph_revision;
    }
    return true;
}

double Simulation::passage_integrity(const RouteEdge& edge) const {
    if (!edge.departure_gate_id) return 1;
    const auto& world = world_entities();
    const auto integrity = [&](std::uint32_t gate) {
        const auto* installation = world.try_get<GateInstallation>(world.resolve(gate));
        return installation ? installation->integrity : 0.0;
    };
    return std::min(integrity(edge.departure_gate_id), integrity(edge.arrival_gate_id));
}

Simulation::PassageState Simulation::passage_state(const RouteEdge& edge, std::uint32_t ship) const {
    return {warp_weather(edge, ship), passage_integrity(edge), edge.available};
}

bool Simulation::passage_open(const RouteEdge& edge, std::uint32_t ship) const {
    return passage_state(edge, ship).open();
}

void WorldData::OrbitSchedule::initialize(const WorldLookup& lookup,
        std::uint32_t active, const std::optional<CircularPairDefinition>& pair) {

    live.reserve(lookup.systems.size());
    for (const auto& [id, position] : lookup.systems) {
        // Маяк следует аналитической орбите. Для чтения его имени или ID
        // поддерживать движение всей системы на каждом шаге не требуется.
        if (id == active || (pair && id == pair->system)) live.push_back(position);
        else deferred.insert(id);
    }
}

void Simulation::defer_empty_systems() {
    orbits.initialize(world_lookup, active_star_system_id, circular_pair);
    for (const auto& participant : local_participants()) find_star_system(participant.system);
}

WorldSystem& WorldData::OrbitSchedule::observe(WorldUniverse& universe, const WorldLookup& lookup,
        SystemPosition position) {
    auto& system = universe.galaxies[position.galaxy].star_systems[position.system];
    if (deferred.empty()) return system;
    const auto entry = deferred.find(system.id);
    if (entry == deferred.end()) return system;
    const auto& order = lookup.orbit_orders.at(system.id);
    OrbitalMotionSystem motion;
    // Восстанавливаем обе границы шага для интерполяции и непрерывных столкновений.
    motion.update(system, previous, {}, order);
    motion.update(system, published, {}, order);
    live.push_back(position);
    deferred.erase(entry);
    return system;
}

const WorldGalaxy& WorldData::OrbitSchedule::observe_galaxy(WorldUniverse& universe, const WorldLookup& lookup,
        std::size_t index) {
    const auto& galaxy = universe.galaxies[index];
    if (pending())
        for (std::size_t i = 0; i < galaxy.star_systems.size(); ++i) observe(universe, lookup, {index, i});
    return galaxy;
}

const WorldUniverse& Simulation::universe() const {
    for (std::size_t i = 0; i < universe_state.galaxies.size() && orbits.pending(); ++i)
        orbits.observe_galaxy(universe_state, world_lookup, i);
    return universe_state;
}

const WorldSystem& Simulation::system_at(SystemPosition position) const {
    return orbits.observe(universe_state, world_lookup, position);
}

const WorldSystem* Simulation::map_system(std::uint32_t system_id) const {
    const auto found = world_lookup.systems.find(system_id);
    if (found == world_lookup.systems.end()) return nullptr;
    const auto position = found->second;
    return &universe_state.galaxies[position.galaxy].star_systems[position.system];
}

const WorldSystem* Simulation::find_star_system(std::uint32_t system_id) const {
    const auto found = world_lookup.systems.find(system_id);
    return found == world_lookup.systems.end() ? nullptr : &system_at(found->second);
}

WorldSystem* Simulation::find_star_system_mutable(std::uint32_t system_id) {
    const auto found = world_lookup.systems.find(system_id);
    if (found == world_lookup.systems.end()) return nullptr;
    return &orbits.observe(universe_state, world_lookup, found->second);
}

const WorldSystem* Simulation::find_star_system_for_beacon(std::uint32_t beacon_id) const {
    const auto found = world_lookup.beacons.find(beacon_id);
    return found == world_lookup.beacons.end() ? nullptr : &system_at(found->second.system);
}

const WorldGalaxy* Simulation::map_galaxy_for_system(std::uint32_t system_id) const {
    const auto found = world_lookup.systems.find(system_id);
    return found == world_lookup.systems.end() ? nullptr : &atlas()[found->second.galaxy];
}

const WorldGalaxy* Simulation::map_galaxy_for_beacon(std::uint32_t beacon_id) const {
    const auto found = world_lookup.beacons.find(beacon_id);
    return found == world_lookup.beacons.end() ? nullptr : &atlas()[found->second.system.galaxy];
}

const WorldSystem* Simulation::map_system_for_beacon(std::uint32_t beacon_id) const {
    const auto found = world_lookup.beacons.find(beacon_id);
    if (found == world_lookup.beacons.end()) return nullptr;
    const auto position = found->second.system;
    return &atlas()[position.galaxy].star_systems[position.system];
}

const BeaconRead* Simulation::map_beacon(std::uint32_t beacon_id) const {
    const auto found = world_lookup.beacons.find(beacon_id);
    if (found == world_lookup.beacons.end()) return nullptr;
    const auto position = found->second.system;
    return &atlas()[position.galaxy].star_systems[position.system].navigation_beacons[found->second.beacon];
}

const BeaconRead* Simulation::find_beacon(std::uint32_t beacon_id) const {
    const auto found = world_lookup.beacons.find(beacon_id);
    return found == world_lookup.beacons.end() ? nullptr
        : &system_at(found->second.system).navigation_beacons[found->second.beacon];
}

const BeaconRead* Simulation::find_nearest_beacon(
    const Vec2& position,
    double radius
) const {
    const WorldSystem& system = active_star_system();

    const BeaconRead* best = nullptr;
    double best_distance = radius;

    for (const BeaconRead& beacon : system.navigation_beacons) {
        const double distance = (beacon.body.position - position).length();

        if (beacon.jump_available && distance <= best_distance) {
            best = &beacon;
            best_distance = distance;
        }
    }

    return best;
}

const RouteNode* Simulation::route_node_for_beacon(std::uint32_t beacon_id) const {
    return universe_state.navigation_network.find_node_by_beacon(beacon_id);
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
    orbits.publish(clock.time());
    const auto update = [&](WorldSystem& system) {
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
    };
    if (orbits.pending()) {
        for (auto position : orbits.active_systems())
            update(universe_state.galaxies[position.galaxy].star_systems[position.system]);
    } else {
        for (auto& galaxy : universe_state.galaxies)
            for (auto& system : galaxy.star_systems) update(system);
    }
}

} // namespace sim
