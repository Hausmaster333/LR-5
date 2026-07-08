#pragma once

#include "sim/World.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

enum class RouteEdgeType {
    Standard,
    Express,
    Safe,
    Risky,
    Interstellar,
    Intergalactic
};

enum class RouteCostMode {
    Balanced,
    Fast,
    Safe
};

struct RouteNode {
    std::uint32_t id{0};
    std::uint32_t beacon_id{0};
};

struct RouteEdge {
    std::uint32_t from_node_id{0};
    std::uint32_t to_node_id{0};
    double estimated_time{0.0};
    double risk{0.0};
    double distance{0.0};
    double distance_light_years{0.0};
    std::string name;
    RouteEdgeType type{RouteEdgeType::Standard};
    bool available{true};
};

struct Route {
    bool success{false};
    std::string error;
    std::vector<std::uint32_t> node_ids;
    std::vector<std::uint32_t> beacon_ids;
    double total_estimated_time{0.0};
    double total_risk{0.0};
    double total_cost{0.0};
};

struct RoutePreviewResult {
    bool success{false};
    std::string error;
    std::vector<Route> routes;
};

class RouteGraph {
public:
    void clear();
    void add_node(const RouteNode& node);
    void add_edge(const RouteEdge& edge);

    const std::vector<RouteNode>& nodes() const { return route_nodes; }
    const std::vector<RouteEdge>& edges() const { return route_edges; }

    const RouteNode* find_node(std::uint32_t node_id) const;
    const RouteNode* find_node_by_beacon(std::uint32_t beacon_id) const;

private:
    std::vector<RouteNode> route_nodes;
    std::vector<RouteEdge> route_edges;
};

class RoutePlanner {
public:
    Route find_route(
        const RouteGraph& graph,
        std::uint32_t start_node_id,
        std::uint32_t target_node_id
    ) const;

    std::vector<Route> find_routes(
        const RouteGraph& graph,
        std::uint32_t start_node_id,
        std::uint32_t target_node_id,
        RouteCostMode mode = RouteCostMode::Balanced,
        std::size_t maximum_routes = 3
    ) const;
};

struct NavigationNetwork {
    RouteGraph route_graph;
};

struct Galaxy {
    std::uint32_t id{0};
    std::string name;
    Vec2 universe_position_ly;
    std::vector<StarSystem> star_systems;
    NavigationNetwork navigation_network;
};

struct Universe {
    std::vector<Galaxy> galaxies;
    NavigationNetwork navigation_network;
};

} // namespace sim
