#include "sim/Navigation.hpp"

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>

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

std::uint64_t edge_key(std::uint32_t from_node_id, std::uint32_t to_node_id) {
    return (static_cast<std::uint64_t>(from_node_id) << 32) | to_node_id;
}

Route shortest_route(
    const RouteGraph& graph,
    std::uint32_t start_node_id,
    std::uint32_t target_node_id,
    RouteCostMode mode,
    const std::unordered_set<std::uint64_t>& blocked_edges,
    const std::unordered_set<std::uint32_t>& blocked_nodes
) {
    struct QueueEntry {
        double cost{0.0};
        std::uint32_t node_id{0};
    };

    const auto greater_cost = [](const QueueEntry& left, const QueueEntry& right) {
        return left.cost > right.cost;
    };
    std::priority_queue<
        QueueEntry,
        std::vector<QueueEntry>,
        decltype(greater_cost)
    > queue(greater_cost);
    std::unordered_map<std::uint32_t, double> distances;
    std::unordered_map<std::uint32_t, std::uint32_t> previous;

    distances[start_node_id] = 0.0;
    queue.push({0.0, start_node_id});

    while (!queue.empty()) {
        const QueueEntry current = queue.top();
        queue.pop();

        const auto distance = distances.find(current.node_id);

        if (distance == distances.end() || current.cost > distance->second) {
            continue;
        }

        if (current.node_id == target_node_id) {
            break;
        }

        for (const RouteEdge& edge : graph.edges()) {
            if (!edge.available
                || edge.from_node_id != current.node_id
                || blocked_edges.count(edge_key(edge.from_node_id, edge.to_node_id)) > 0
                || blocked_nodes.count(edge.to_node_id) > 0) {
                continue;
            }

            const double next_cost = current.cost + route_edge_cost(edge, mode);
            const auto known = distances.find(edge.to_node_id);

            if (known != distances.end() && next_cost >= known->second) {
                continue;
            }

            distances[edge.to_node_id] = next_cost;
            previous[edge.to_node_id] = current.node_id;
            queue.push({next_cost, edge.to_node_id});
        }
    }

    if (distances.find(target_node_id) == distances.end()) {
        Route result;
        result.error = "Маршрут не найден";
        return result;
    }

    std::vector<std::uint32_t> reversed_path{target_node_id};

    while (reversed_path.back() != start_node_id) {
        const auto parent = previous.find(reversed_path.back());

        if (parent == previous.end()) {
            Route result;
            result.error = "Маршрут повреждён";
            return result;
        }

        reversed_path.push_back(parent->second);
    }

    std::reverse(reversed_path.begin(), reversed_path.end());
    return build_route(graph, reversed_path, mode);
}

bool same_path(
    const Route& route,
    const std::vector<std::uint32_t>& node_path
) {
    return route.node_ids == node_path;
}

bool has_prefix(
    const Route& route,
    const std::vector<std::uint32_t>& prefix
) {
    return route.node_ids.size() >= prefix.size()
        && std::equal(prefix.begin(), prefix.end(), route.node_ids.begin());
}

bool route_less(const Route& left, const Route& right) {
    if (left.total_cost != right.total_cost) {
        return left.total_cost < right.total_cost;
    }

    if (left.total_estimated_time != right.total_estimated_time) {
        return left.total_estimated_time < right.total_estimated_time;
    }

    return left.total_risk < right.total_risk;
}

bool contains_route(
    const std::vector<Route>& routes,
    const std::vector<std::uint32_t>& node_path
) {
    return std::any_of(
        routes.begin(),
        routes.end(),
        [&](const Route& route) {
            return same_path(route, node_path);
        }
    );
}

std::vector<std::uint32_t> route_prefix(
    const Route& route,
    std::size_t last_index
) {
    return {
        route.node_ids.begin(),
        route.node_ids.begin() + static_cast<std::ptrdiff_t>(last_index + 1)
    };
}

Route join_route(
    const RouteGraph& graph,
    const std::vector<std::uint32_t>& root_path,
    const Route& spur_route,
    RouteCostMode mode
) {
    std::vector<std::uint32_t> joined = root_path;

    joined.insert(
        joined.end(),
        std::next(spur_route.node_ids.begin()),
        spur_route.node_ids.end()
    );

    return build_route(graph, joined, mode);
}

void add_yen_candidates(
    const RouteGraph& graph,
    const Route& previous_route,
    const std::vector<Route>& accepted,
    RouteCostMode mode,
    std::vector<Route>& candidates
) {
    for (std::size_t spur_index = 0;
         spur_index + 1 < previous_route.node_ids.size();
         spur_index++) {
        const std::vector<std::uint32_t> root_path = route_prefix(
            previous_route,
            spur_index
        );
        std::unordered_set<std::uint64_t> blocked_edges;
        std::unordered_set<std::uint32_t> blocked_nodes(
            root_path.begin(),
            std::prev(root_path.end())
        );

        for (const Route& route : accepted) {
            if (route.node_ids.size() > spur_index + 1
                && has_prefix(route, root_path)) {
                blocked_edges.insert(edge_key(
                    route.node_ids[spur_index],
                    route.node_ids[spur_index + 1]
                ));
            }
        }

        const Route spur_route = shortest_route(
            graph,
            root_path.back(),
            previous_route.node_ids.back(),
            mode,
            blocked_edges,
            blocked_nodes
        );

        if (!spur_route.success) {
            continue;
        }

        Route candidate = join_route(graph, root_path, spur_route, mode);

        if (!candidate.success
            || contains_route(accepted, candidate.node_ids)
            || contains_route(candidates, candidate.node_ids)) {
            continue;
        }

        candidates.push_back(std::move(candidate));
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
    if (maximum_routes == 0
        || !graph.find_node(start_node_id)
        || !graph.find_node(target_node_id)) {
        return {};
    }

    const Route first = shortest_route(
        graph,
        start_node_id,
        target_node_id,
        mode,
        {},
        {}
    );

    if (!first.success) {
        return {};
    }

    std::vector<Route> accepted{first};
    std::vector<Route> candidates;

    while (accepted.size() < maximum_routes) {
        add_yen_candidates(
            graph,
            accepted.back(),
            accepted,
            mode,
            candidates
        );

        if (candidates.empty()) {
            break;
        }

        const auto best = std::min_element(
            candidates.begin(),
            candidates.end(),
            route_less
        );
        accepted.push_back(*best);
        candidates.erase(best);
    }

    return accepted;
}

} // namespace sim
