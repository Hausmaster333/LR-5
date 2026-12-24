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
        edge.gate_id ? travel::Passage::Gate : travel::Passage::Corridor,
        edge.gate_id, edge.open(), edge.access_allowed,
        {duration.value_or(0), edge.travel_use, edge.hazard()},
        !duration && std::isfinite(edge.estimated_time) && edge.estimated_time > 0.0
    };
}

travel::Profile travel_profile(RouteCostMode mode) {
    if (mode == RouteCostMode::EarliestArrival) return {1.0, 0.0, 0.0, 0.0};
    return {1.0, 0.0, 0.0, mode == RouteCostMode::Fast ? 3.0 : mode == RouteCostMode::Safe ? 160.0 : 90.0};
}

void RouteGraph::clear() {
    route_nodes.clear();
    route_edges.clear();
    outgoing_by_position.clear();
    nodes_by_id.clear();
    nodes_by_beacon.clear();
    ++graph_revision;
    ++topology_generation;
}

void RouteGraph::add_node(const RouteNode& node) {
    const auto id = node.id;
    const auto beacon = node.beacon_id;
    const auto position = route_nodes.size();
    if (nodes_by_id.contains(id) || nodes_by_beacon.contains(beacon)) {
        throw std::invalid_argument("RouteGraph: duplicate node or beacon ID");
    }
    try {
        nodes_by_id.emplace(id, position);
        nodes_by_beacon.emplace(beacon, position);
        outgoing_by_position.emplace_back();
        route_nodes.push_back(node);
    } catch (...) {
        // Все ключи выше новые; ни один существующий узел не изменён.
        nodes_by_id.erase(id);
        nodes_by_beacon.erase(beacon);
        if (outgoing_by_position.size() > position) outgoing_by_position.pop_back();
        throw;
    }
    ++graph_revision;
    ++topology_generation;
}

void RouteGraph::add_edge(const RouteEdge& edge) {
    if (!edge.conditions.valid(edge.gate_id != 0))
        throw std::invalid_argument("RouteGraph: invalid warp conditions");
    if (next_edge_id == std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("RouteGraph: edge IDs exhausted");
    }
    const auto source = nodes_by_id.find(edge.from_node_id);
    if (source == nodes_by_id.end() || !nodes_by_id.contains(edge.to_node_id)) {
        throw std::invalid_argument("RouteGraph: missing edge endpoint");
    }
    auto stored = edge;
    stored.id = graph::EdgeId{next_edge_id};
    auto& outgoing = outgoing_by_position[source->second];
    outgoing.push_back(stored.id);
    try {
        route_edges.push_back(std::move(stored));
    } catch (...) {
        outgoing.pop_back();
        throw;
    }
    ++next_edge_id;
    ++graph_revision;
    ++topology_generation;
}

RouteGraph RouteGraph::subset(std::span<const graph::EdgeId> selected) const {
    RouteGraph result;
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

const RouteEdge* RouteGraph::find_edge(graph::EdgeId id) const {
    if (route_edges.empty() || id.value < route_edges.front().id.value) return nullptr;
    const auto offset = id.value - route_edges.front().id.value;
    if (offset < route_edges.size() && route_edges[offset].id == id) return &route_edges[offset];
    if (id.value > route_edges.back().id.value) return nullptr;
    const auto found = std::ranges::lower_bound(route_edges, id.value, {}, [](const auto& edge) {
        return edge.id.value;
    });
    return found != route_edges.end() && found->id == id ? &*found : nullptr;
}

bool RouteGraph::set_edge_snapshot(graph::EdgeId id, bool open, bool allowed, double risk) {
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


bool RouteGraph::set_conditions(graph::EdgeId id, WarpConditions conditions) {
    const auto* edge = find_edge(id);
    if (!edge || !conditions.valid(edge->gate_id != 0)) return false;
    for (auto& direction : route_edges) {
        if (direction.id == id) direction.conditions = conditions;
        else if (edge->gate_id && direction.gate_id == edge->gate_id)
            direction.conditions.gate_integrity = conditions.gate_integrity;
    }
    ++graph_revision;
    return true;
}

bool RouteGraph::set_edge_status(graph::EdgeId id, bool open, bool allowed) {
    const auto* existing = find_edge(id);
    if (!existing) return false;
    auto& edge = route_edges[existing - route_edges.data()];
    edge.available = open;
    edge.access_allowed = allowed;
    if (edge.gate_id) {
        for (auto& direction : route_edges) {
            if (direction.gate_id == edge.gate_id) direction.available = open;
        }
    }
    ++graph_revision;
    return true;
}

const RouteNode* RouteGraph::find_node(std::uint32_t node_id) const {
    const auto found = nodes_by_id.find(node_id);
    return found == nodes_by_id.end() ? nullptr : &route_nodes[found->second];
}

std::span<const graph::EdgeId> RouteGraph::outgoing_edges(std::uint32_t node_id) const {
    const auto found = nodes_by_id.find(node_id);
    return found == nodes_by_id.end() ? std::span<const graph::EdgeId>{}
        : std::span<const graph::EdgeId>{outgoing_by_position[found->second]};
}

const RouteNode* RouteGraph::find_node_by_beacon(std::uint32_t beacon_id) const {
    const auto found = nodes_by_beacon.find(beacon_id);
    return found == nodes_by_beacon.end() ? nullptr : &route_nodes[found->second];
}

} // namespace sim
