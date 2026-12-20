#include "sim/Navigation.hpp"
#include <cmath>

#include "travel/planner.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace sim {

travel::Link travel_link(const RouteEdge& edge) {
    return {
        edge.gate_id ? travel::Passage::Gate : travel::Passage::Corridor,
        edge.gate_id, edge.available, edge.access_allowed,
        {travel::duration_ticks(edge.estimated_time).value_or(0), edge.travel_use, edge.risk}
    };
}

travel::Profile travel_profile(RouteCostMode mode) {
    if (mode == RouteCostMode::EarliestArrival) return {1.0, 0.0, 0.0, 0.0};
    return {1.0, 0.0, 0.0, mode == RouteCostMode::Fast ? 3.0 : mode == RouteCostMode::Safe ? 160.0 : 90.0};
}

void RouteGraph::clear() {
    route_nodes.clear();
    route_edges.clear();
    ++graph_revision;
}

void RouteGraph::add_node(const RouteNode& node) {
    route_nodes.push_back(node);
    ++graph_revision;
}

void RouteGraph::add_edge(const RouteEdge& edge) {
    if (next_edge_id == std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("RouteGraph: edge IDs exhausted");
    }
    auto stored = edge;
    stored.id = graph::EdgeId{next_edge_id};
    route_edges.push_back(std::move(stored));
    ++next_edge_id;
    ++graph_revision;
}

const RouteEdge* RouteGraph::find_edge(graph::EdgeId id) const {
    if (route_edges.empty() || id.value < route_edges.front().id.value) return nullptr;
    const auto offset = id.value - route_edges.front().id.value;
    return offset < route_edges.size() ? &route_edges[offset] : nullptr;
}

bool RouteGraph::set_edge_snapshot(graph::EdgeId id, bool open, bool allowed, double risk) {
    if (!std::isfinite(risk) || risk < 0.0 || !find_edge(id)) return false;
    auto& edge = route_edges[id.value - route_edges.front().id.value];
    if (edge.risk != risk || edge.available != open || edge.access_allowed != allowed) {
        edge.risk = risk;
        edge.available = open;
        edge.access_allowed = allowed;
        ++graph_revision;
    }
    return true;
}


bool RouteGraph::set_edge_status(graph::EdgeId id, bool open, bool allowed) {
    const auto* existing = find_edge(id);
    if (!existing) return false;
    auto& edge = route_edges[id.value - route_edges.front().id.value];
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
    const auto iterator = std::find_if(
        route_nodes.begin(),
        route_nodes.end(),
        [node_id](const RouteNode& node) {
            return node.id == node_id;
        }
    );

    return iterator == route_nodes.end() ? nullptr : &*iterator;
}

const RouteNode* RouteGraph::find_node_by_beacon(std::uint32_t beacon_id) const {
    const auto iterator = std::find_if(
        route_nodes.begin(),
        route_nodes.end(),
        [beacon_id](const RouteNode& node) {
            return node.beacon_id == beacon_id;
        }
    );

    return iterator == route_nodes.end() ? nullptr : &*iterator;
}

Route RoutePlanner::find_route(
    const RouteGraph& graph,
    std::uint32_t start_node_id,
    std::uint32_t target_node_id
) const {
    std::vector<Route> routes = find_routes(
        graph,
        start_node_id,
        target_node_id,
        RouteCostMode::Balanced,
        1
    );

    if (!routes.empty()) {
        return routes.front();
    }

    Route result;
    result.error = graph.find_node(start_node_id) && graph.find_node(target_node_id)
        ? "Маршрут не найден"
        : "Узел маршрута не найден";
    return result;
}

std::vector<Route> RoutePlanner::find_routes(
    const RouteGraph& graph,
    std::uint32_t start_node_id,
    std::uint32_t target_node_id,
    RouteCostMode mode,
    std::size_t maximum_routes,
    travel::Resources available,
    const std::function<bool(const RouteEdge&)>& allow_edge,
    search::SearchLimits limits,
    RouteSearchDiagnostics* diagnostics
) const {
    if (diagnostics) *diagnostics = {search::YenStatus::InvalidQuery, 0};
    if (maximum_routes == 0) {
        if (diagnostics) diagnostics->outcome = search::YenStatus::Complete;
        return {};
    }
    travel::Network network;
    std::map<std::uint32_t, graph::VertexId> vertices;
    std::vector<const RouteEdge*> original_edges;
    for (const auto& node : graph.nodes()) {
        if (!vertices.contains(node.id)) vertices.emplace(node.id, network.add_vertex());
    }
    if (!vertices.contains(start_node_id) || !vertices.contains(target_node_id)) return {};
    for (const auto& edge : graph.edges()) {
        if (!vertices.contains(edge.from_node_id) || !vertices.contains(edge.to_node_id)) continue;
        auto link = travel_link(edge);
        link.open = link.open && (!allow_edge || allow_edge(edge));
        network.add_edge(vertices.at(edge.from_node_id), vertices.at(edge.to_node_id), link);
        original_edges.push_back(&edge);
    }
    const auto candidate_limit = maximum_routes > 32 ? maximum_routes : 32;
    const auto result = travel::plan(network, vertices.at(start_node_id), vertices.at(target_node_id),
        travel_profile(mode), available, graph.revision(), candidate_limit, limits);
    if (diagnostics) *diagnostics = {result.outcome, result.metrics.expanded};
    std::vector<Route> routes;
    for (const auto& option : result.routes) {
        if (routes.size() >= maximum_routes) break;
        Route route;
        route.success = true;
        route.cost_mode = mode;
        route.graph_revision = option.revision;
        route.total_cost = option.cost;
        route.total_estimated_time = static_cast<double>(option.duration) / travel::ticks_per_second;
        route.node_ids.push_back(start_node_id);
        route.beacon_ids.push_back(graph.find_node(start_node_id)->beacon_id);
        for (const auto& leg : option.legs) {
            const auto& original = *original_edges.at(leg.edge.value);
            route.legs.push_back({original.id, {original.from_node_id}, {original.to_node_id}, leg.quote});
            route.node_ids.push_back(original.to_node_id);
            route.beacon_ids.push_back(graph.find_node(original.to_node_id)->beacon_id);
            route.total_risk += leg.quote.metrics.hazard;
        }
        routes.push_back(std::move(route));
    }
    return routes;
}

} // namespace sim
