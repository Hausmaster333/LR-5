#include "sim/navigation/route_planner.hpp"
#include <cmath>

#include "travel/planner.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace sim {

travel::Link travel_link(const RouteEdge& edge) {
    const auto duration = travel::duration_ticks(edge.estimated_time);
    return {
        edge.departure_gate_id ? travel::Passage::Gate : travel::Passage::Corridor,
        edge.departure_gate_id, edge.available, edge.access_allowed,
        {duration.value_or(0), edge.travel_use, edge.hazard()},
        !duration && std::isfinite(edge.estimated_time) && edge.estimated_time > 0.0
    };
}

travel::Profile travel_profile(RouteCostMode mode) {
    if (mode == RouteCostMode::EarliestArrival) return {1.0, 0.0, 0.0, 0.0};
    return {1.0, 0.0, 0.0, mode == RouteCostMode::Fast ? 3.0 : mode == RouteCostMode::Safe ? 160.0 : 90.0};
}

// Полная независимая копия нужна при публикации региона и копировании мира.
NavigationNetwork::NavigationNetwork(const NavigationNetwork& other) {
    for (const auto& node : other.nodes()) add_node(node);
    for (const auto& edge : other.edges()) {
        next_edge_id = edge.id.value;
        add_edge(edge);
    }
    next_edge_id = other.next_edge_id;
    graph_revision = other.graph_revision;
    topology_generation = other.topology_generation;
}

NavigationNetwork& NavigationNetwork::operator=(const NavigationNetwork& other) {
    if (this != &other) *this = NavigationNetwork(other);
    return *this;
}

void NavigationNetwork::clear() {
    topology->clear();
    route_edges.clear();
    nodes_by_id.clear();
    nodes_by_beacon.clear();
    ++graph_revision;
    ++topology_generation;
}

void NavigationNetwork::add_node(const RouteNode& node) {
    const auto id = node.id;
    const auto beacon = node.beacon_id;
    if (nodes_by_id.contains(id) || nodes_by_beacon.contains(beacon)) {
        throw std::invalid_argument("NavigationNetwork: duplicate node or beacon ID");
    }
    try {
        auto& by_id = nodes_by_id[id];
        auto& by_beacon = nodes_by_beacon[beacon];
        by_id = by_beacon = topology->add_vertex(node);
    } catch (...) {
        // Все ключи выше новые; ни один существующий узел не изменён.
        nodes_by_id.erase(id);
        nodes_by_beacon.erase(beacon);
        throw;
    }
    ++graph_revision;
    ++topology_generation;
}

void NavigationNetwork::add_edge(const RouteEdge& edge) {
    if ((edge.departure_gate_id == 0) != (edge.arrival_gate_id == 0) ||
        (edge.departure_gate_id && edge.departure_gate_id == edge.arrival_gate_id))
        throw std::invalid_argument("NavigationNetwork: expected two distinct gates or a corridor");
    if (!edge.conditions.valid())
        throw std::invalid_argument("NavigationNetwork: invalid warp conditions");
    if (next_edge_id == std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("NavigationNetwork: edge IDs exhausted");
    }
    const auto source = nodes_by_id.find(edge.from_node_id);
    if (source == nodes_by_id.end() || !nodes_by_id.contains(edge.to_node_id)) {
        throw std::invalid_argument("NavigationNetwork: missing edge endpoint");
    }
    auto stored = edge;
    stored.id = graph::EdgeId{next_edge_id};
    route_edges.push_back(std::move(stored));
    try {
        topology->add_edge(source->second, nodes_by_id.at(route_edges.back().to_node_id), route_edges.back().id);
    } catch (...) {
        route_edges.pop_back();
        throw;
    }
    ++next_edge_id;
    ++graph_revision;
    ++topology_generation;
}

NavigationNetwork NavigationNetwork::subset(std::span<const graph::EdgeId> selected) const {
    NavigationNetwork result;
    std::vector<graph::EdgeId> ordered(selected.begin(), selected.end());
    std::ranges::sort(ordered, {}, &graph::EdgeId::value);
    for (auto id : ordered) {
        const auto* edge = find_edge(id);
        if (!edge || (!result.route_edges.empty() && result.route_edges.back().id == id)) continue;
        for (auto endpoint : {edge->from_node_id, edge->to_node_id}) {
            if (!result.find_node(endpoint)) result.add_node(*find_node(endpoint));
        }
        // При выполнении маршрута используются исходные ID, включая пропуски.
        result.next_edge_id = id.value;
        result.add_edge(*edge);
    }
    result.next_edge_id = next_edge_id;
    return result;
}

const RouteEdge* NavigationNetwork::find_edge(graph::EdgeId id) const {
    if (route_edges.empty() || id.value < route_edges.front().id.value) return nullptr;
    const auto offset = id.value - route_edges.front().id.value;
    if (offset < route_edges.size() && route_edges[offset].id == id) return &route_edges[offset];
    if (id.value > route_edges.back().id.value) return nullptr;
    const auto found = std::ranges::lower_bound(route_edges, id.value, {}, [](const auto& edge) {
        return edge.id.value;
    });
    return found != route_edges.end() && found->id == id ? &*found : nullptr;
}

bool NavigationNetwork::set_edge_snapshot(graph::EdgeId id, bool open, bool allowed, double risk) {
    const auto* existing = find_edge(id);
    if (!std::isfinite(risk) || risk < 0.0 || !existing) return false;
    auto& edge = route_edges[existing - route_edges.data()];
    if (edge.hazard() != risk || edge.risk != risk || edge.available != open || edge.access_allowed != allowed) {
        // Снимок хранит уже известную агенту итоговую оценку.
        edge.conditions = {};
        edge.risk = risk;
        edge.available = open;
        edge.access_allowed = allowed;
        ++graph_revision;
    }
    return true;
}


bool NavigationNetwork::set_conditions(graph::EdgeId id, WarpConditions conditions) {
    const auto* edge = find_edge(id);
    if (!edge || !conditions.valid()) return false;
    route_edges[edge - route_edges.data()].conditions = conditions;
    ++graph_revision;
    return true;
}

bool NavigationNetwork::set_edge_status(graph::EdgeId id, bool open, bool allowed) {
    const auto* existing = find_edge(id);
    if (!existing) return false;
    auto& edge = route_edges[existing - route_edges.data()];
    edge.available = open;
    edge.access_allowed = allowed;
    ++graph_revision;
    return true;
}

const RouteNode* NavigationNetwork::find_node(std::uint32_t node_id) const {
    const auto found = nodes_by_id.find(node_id);
    return found == nodes_by_id.end() ? nullptr : &topology->vertex(found->second);
}

const RouteNode* NavigationNetwork::find_node_by_beacon(std::uint32_t beacon_id) const {
    const auto found = nodes_by_beacon.find(beacon_id);
    return found == nodes_by_beacon.end() ? nullptr : &topology->vertex(found->second);
}

} // namespace sim
