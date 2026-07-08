#include "sim/Navigation.hpp"

#include <algorithm>

namespace sim {

namespace {

double route_edge_cost(const RouteEdge& edge, RouteCostMode mode) {
    const double type_factor = edge.type == RouteEdgeType::Express ? 0.90
        : edge.type == RouteEdgeType::Safe ? 0.95
        : edge.type == RouteEdgeType::Risky ? 0.92
        : edge.type == RouteEdgeType::Interstellar ? 1.0
        : edge.type == RouteEdgeType::Intergalactic ? 1.05
        : 1.0;
    const double risk_penalty = mode == RouteCostMode::Fast ? 3.0
        : mode == RouteCostMode::Safe ? 160.0
        : 90.0;

    return edge.estimated_time * type_factor + edge.risk * risk_penalty;
}

const RouteEdge* find_edge(
    const RouteGraph& graph,
    std::uint32_t from_node_id,
    std::uint32_t to_node_id
) {
    const auto iterator = std::find_if(
        graph.edges().begin(),
        graph.edges().end(),
        [from_node_id, to_node_id](const RouteEdge& edge) {
            return edge.available
                && edge.from_node_id == from_node_id
                && edge.to_node_id == to_node_id;
        }
    );

    return iterator == graph.edges().end() ? nullptr : &*iterator;
}

Route build_route(
    const RouteGraph& graph,
    const std::vector<std::uint32_t>& node_path,
    RouteCostMode mode
) {
    Route route;
    route.success = true;
    route.node_ids = node_path;

    for (std::uint32_t node_id : route.node_ids) {
        const RouteNode* node = graph.find_node(node_id);

        if (node) {
            route.beacon_ids.push_back(node->beacon_id);
        }
    }

    for (std::size_t index = 1; index < route.node_ids.size(); index++) {
        const RouteEdge* edge = find_edge(
            graph,
            route.node_ids[index - 1],
            route.node_ids[index]
        );

        if (!edge) {
            route.success = false;
            route.error = "Ребро маршрута не найдено";
            return route;
        }

        route.total_estimated_time += edge->estimated_time;
        route.total_risk += edge->risk;
        route.total_cost += route_edge_cost(*edge, mode);
    }

    return route;
}

bool contains_node(
    const std::vector<std::uint32_t>& nodes,
    std::uint32_t node_id
) {
    return std::find(nodes.begin(), nodes.end(), node_id) != nodes.end();
}

void collect_routes(
    const RouteGraph& graph,
    std::uint32_t current_node_id,
    std::uint32_t target_node_id,
    RouteCostMode mode,
    std::vector<std::uint32_t>& path,
    std::vector<Route>& routes
) {
    if (current_node_id == target_node_id) {
        routes.push_back(build_route(graph, path, mode));
        return;
    }

    if (path.size() >= graph.nodes().size()) {
        return;
    }

    for (const RouteEdge& edge : graph.edges()) {
        if (!edge.available || edge.from_node_id != current_node_id) {
            continue;
        }

        if (contains_node(path, edge.to_node_id)) {
            continue;
        }

        path.push_back(edge.to_node_id);
        collect_routes(graph, edge.to_node_id, target_node_id, mode, path, routes);
        path.pop_back();
    }
}

} // namespace

void RouteGraph::clear() {
    route_nodes.clear();
    route_edges.clear();
}

void RouteGraph::add_node(const RouteNode& node) {
    route_nodes.push_back(node);
}

void RouteGraph::add_edge(const RouteEdge& edge) {
    route_edges.push_back(edge);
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
    std::size_t maximum_routes
) const {
    if (!graph.find_node(start_node_id) || !graph.find_node(target_node_id)) {
        return {};
    }

    std::vector<Route> routes;
    std::vector<std::uint32_t> path{start_node_id};

    collect_routes(graph, start_node_id, target_node_id, mode, path, routes);

    routes.erase(
        std::remove_if(
            routes.begin(),
            routes.end(),
            [](const Route& route) {
                return !route.success;
            }
        ),
        routes.end()
    );

    std::sort(
        routes.begin(),
        routes.end(),
        [](const Route& left, const Route& right) {
            if (left.total_cost != right.total_cost) {
                return left.total_cost < right.total_cost;
            }

            if (left.total_estimated_time != right.total_estimated_time) {
                return left.total_estimated_time < right.total_estimated_time;
            }

            return left.total_risk < right.total_risk;
        }
    );

    if (routes.size() > maximum_routes) {
        routes.resize(maximum_routes);
    }

    return routes;
}

} // namespace sim
