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
        edge.gate_id, edge.available, edge.access_allowed,
        {duration.value_or(0), edge.travel_use, edge.risk},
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
    RouteSearchDiagnostics* diagnostics,
    bool conservative
) const {
    if (diagnostics) {
        *diagnostics = {};
        diagnostics->status = search::SearchStatus::InvalidQuery;
    }
    if (maximum_routes == 0) {
        if (diagnostics) diagnostics->coverage = RouteCoverage::SampleLimit;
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
    const auto result = travel::plan(network, vertices.at(start_node_id), vertices.at(target_node_id),
        travel_profile(mode), available, graph.revision(), maximum_routes, limits, conservative);
    if (diagnostics) {
        auto& d = *diagnostics;
        d.status.reset();
        d.outcome = result.outcome;
        d.expanded = result.metrics.expanded;
        d.examined = result.examined;
        d.resource_rejected = result.resource_rejected;
        d.resource_edges_filtered = result.resource_edges_filtered;
        if (result.routes.empty() && (d.resource_rejected || d.resource_edges_filtered))
            d.refusal = RouteRefusal::ResourceLimited;
        switch (result.outcome) {
            case search::YenStatus::Complete:
                d.coverage = RouteCoverage::SampleLimit;
                if (!result.routes.empty()) d.status = search::SearchStatus::Found;
                break;
            case search::YenStatus::Exhausted:
                d.coverage = RouteCoverage::Exhausted;
                if (!result.routes.empty()) d.status = search::SearchStatus::Found;
                else if (result.cost_rejected) d.status = search::SearchStatus::CostLimitReached;
                else if (d.refusal == RouteRefusal::None) d.status = search::SearchStatus::NoPath;
                break;
            case search::YenStatus::BudgetExceeded:
                d.coverage = RouteCoverage::BudgetLimit;
                d.status = search::SearchStatus::BudgetExceeded;
                break;
            case search::YenStatus::CostLimitReached:
                d.coverage = RouteCoverage::Interrupted;
                d.status = search::SearchStatus::CostLimitReached;
                break;
            case search::YenStatus::InvalidQuery:
                d.status = search::SearchStatus::InvalidQuery;
                break;
            case search::YenStatus::InvalidCost:
                d.coverage = RouteCoverage::Interrupted;
                d.status = search::SearchStatus::InvalidCost;
                break;
        }
        if (result.cost_rejected && !d.status) d.status = search::SearchStatus::CostLimitReached;
        if (d.refusal != RouteRefusal::None && d.coverage == RouteCoverage::Exhausted &&
            d.resource_edges_filtered) d.coverage = RouteCoverage::Interrupted;
    }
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

const char* route_search_error(const RouteSearchDiagnostics& search) {
    if (search.status == search::SearchStatus::BudgetExceeded) return "Исчерпан бюджет поиска";
    if (search.status == search::SearchStatus::InvalidQuery) return "Некорректный запрос маршрута";
    if (search.status == search::SearchStatus::InvalidCost) return "Некорректная стоимость перехода";
    if (search.status == search::SearchStatus::CostLimitReached) return "Превышен предел стоимости маршрута";
    if (search.refusal == RouteRefusal::ResourceLimited) return "Не хватает ресурсов среди проверенных вариантов";
    if (search.status == search::SearchStatus::NoPath) return "В этом снимке навигации пути нет";
    if (search.coverage == RouteCoverage::SampleLimit) return "Достигнут предел выборки маршрутов";
    return "Проверка маршрута не завершена";
}

} // namespace sim
