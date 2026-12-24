#include "sim/simulation.hpp"

namespace sim {

struct FactionMember {
    using SnapshotStorage = void;

    factions::FactionId id;
};

struct FacilityAccess {
    using SnapshotStorage = void;

    factions::AccessRule rule;
};

static factions::AccessRule facility_access(const WorldRegistry& world, std::uint32_t facility) {
    const auto* access = world.try_get<FacilityAccess>(world.resolve(facility));
    return access ? access->rule : factions::AccessRule{factions::AccessPolicy::PublicAccess, std::nullopt};
}

static void set_facility_access(WorldRegistry& world, ecs::Entity facility, factions::AccessRule rule) {
    if (auto* access = world.try_get<FacilityAccess>(facility)) {
        access->rule = rule;
    } else {
        world.emplace<FacilityAccess>(facility, FacilityAccess{rule});
    }
}

void Simulation::set_ship_faction(std::uint32_t ship, factions::FactionId faction) {
    const auto entity = world_entities().resolve(ship);
    if (entity == ecs::null_entity) return;
    if (auto* member = world_entities().try_get<FactionMember>(entity)) {
        member->id = faction;
    } else {
        world_entities().emplace<FactionMember>(entity, FactionMember{faction});
    }
}

void Simulation::set_edge_policy(graph::EdgeId edge, factions::AccessRule rule) {
    edge_policies.insert_or_assign(edge.value, rule);
}

void Simulation::set_gate_policy(std::uint32_t gate, factions::AccessRule rule) {
    const auto entity = world_entities().resolve(gate);
    if (world_entities().try_get<GateEndpoints>(entity)) set_facility_access(world_entities(), entity, rule);
}

void Simulation::set_station_policy(std::uint32_t station, factions::AccessRule rule) {
    const auto entity = world_entities().resolve(station);
    if (world_entities().try_get<DockingPorts>(entity)) set_facility_access(world_entities(), entity, rule);
}

void Simulation::set_system_controller(std::uint32_t system, factions::FactionId faction) {
    system_controllers.insert_or_assign(system, faction);
}

std::optional<factions::FactionId> Simulation::ship_faction(std::uint32_t ship) const {
    const auto* member = world_entities().try_get<FactionMember>(world_entities().resolve(ship));
    return member ? std::optional{member->id} : std::nullopt;
}

std::optional<factions::FactionId> Simulation::gate_owner(const RouteEdge& edge) const {
    const auto exact = edge_policies.find(edge.id.value);
    if (exact != edge_policies.end() && exact->second.owner) return exact->second.owner;
    return facility_access(world_entities(), edge.gate_id).owner;
}

std::optional<factions::FactionId> Simulation::system_controller(std::uint32_t system) const {
    const auto found = system_controllers.find(system);
    return found == system_controllers.end() ? std::nullopt : std::optional{found->second};
}

bool Simulation::edge_access_for_ship(std::uint32_t ship, const RouteEdge& edge) const {
    if (!edge.access_allowed) return false;
    const auto actor = ship_faction(ship);
    const auto exact = edge_policies.find(edge.id.value);
    if (!factions::allows(exact == edge_policies.end() ? factions::AccessRule{factions::AccessPolicy::PublicAccess, std::nullopt} : exact->second,
        actor, ship, {factions::ObjectKind::Edge, edge.id.value}, faction_diplomacy, passage_permits)) return false;
    if (!edge.gate_id) return true;
    return factions::allows(facility_access(world_entities(), edge.gate_id),
        actor, ship, {factions::ObjectKind::Gate, edge.gate_id}, faction_diplomacy, passage_permits);
}

bool Simulation::station_access_for_ship(std::uint32_t ship, std::uint32_t station) const {
    const auto* host = find_docking_host(station);
    if (!host || !host->operational()) return false;
    return factions::allows(facility_access(world_entities(), station),
        ship_faction(ship), ship, {factions::ObjectKind::Station, station}, faction_diplomacy, passage_permits);
}

double Simulation::edge_risk_for_ship(std::uint32_t ship, const RouteEdge& edge) const {
    const auto* node = route_graph().find_node(edge.to_node_id);
    const auto* system = node ? find_star_system_for_beacon(node->beacon_id) : nullptr;
    if (!system) return edge.hazard();
    const auto found = system_controllers.find(system->id);
    if (found == system_controllers.end()) return edge.hazard();
    return factions::hazard({edge.hazard(), 0.0, 1.0}, ship_faction(ship), found->second, faction_diplomacy);
}

factions::InfluenceField Simulation::faction_influence(
    std::span<const factions::InfluenceSource> sources, double lambda) const {
    // Поле описывает связанность инфраструктуры, а не права конкретного корабля.
    std::map<std::uint32_t, std::size_t> index;
    for (const auto& node : route_graph().nodes()) index.emplace(node.id, index.size());
    std::vector<factions::InfluenceEdge> edges;
    edges.reserve(route_graph().edges().size());
    for (const auto& edge : route_graph().edges()) {
        const auto rule = facility_access(world_entities(), edge.gate_id);
        const auto exact = edge_policies.find(edge.id.value);
        const bool closed = (edge.gate_id && rule.policy == factions::AccessPolicy::Closed) ||
            (exact != edge_policies.end() && exact->second.policy == factions::AccessPolicy::Closed);
        const double seconds = edge.estimated_time;
        edges.push_back({index.at(edge.from_node_id), index.at(edge.to_node_id), seconds,
            edge.available && edge.access_allowed && !closed && route_edge_available(edge)});
    }
    return factions::compute_influence(index.size(), edges, sources, lambda);
}

RouteGraph Simulation::live_navigation_for_ship(std::uint32_t ship) const {
    auto snapshot = route_graph();
    for (const auto& edge : route_graph().edges()) {
        snapshot.set_edge_snapshot(edge.id, edge.open(), edge_access_for_ship(ship, edge),
            edge_risk_for_ship(ship, edge));
    }
    return snapshot;
}

} // namespace sim
