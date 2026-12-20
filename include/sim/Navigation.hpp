#pragma once

#include "sim/World.hpp"
#include "travel/model.hpp"
#include "graph/types.hpp"
#include "search/types.hpp"
#include "worldgen/hybrid_search.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

namespace search { enum class YenStatus; }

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
    Safe,
    EarliestArrival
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
    graph::EdgeId id{};
    bool access_allowed{true};
    std::uint32_t gate_id{};
    travel::Resources travel_use;
};

struct Route {
    bool success{false};
    std::string error;
    std::vector<std::uint32_t> node_ids;
    std::vector<std::uint32_t> beacon_ids;
    double total_estimated_time{0.0};
    double total_risk{0.0};
    double total_cost{0.0};
    std::vector<travel::RouteLeg> legs;
    RouteCostMode cost_mode{RouteCostMode::Balanced};
    std::uint64_t graph_revision{};
    std::vector<std::optional<worldgen::FreeWarpLeg>> implicit_legs;
    std::optional<worldgen::HybridProfile> hybrid_profile;

    const worldgen::FreeWarpLeg* implicit_at(std::size_t i) const {
        return i < implicit_legs.size() && implicit_legs[i] ? &*implicit_legs[i] : nullptr;
    }
};

enum class RouteCoverage {
    NotSearched,
    Exhausted,
    SampleLimit,
    BudgetLimit,
    Interrupted,
};

enum class RouteRefusal {
    None,
    ResourceLimited,
    HierarchyInapplicable,
    HierarchyUnpayable,
};

struct RouteSearchDiagnostics {
    std::optional<search::YenStatus> outcome;
    std::size_t expanded{};
    std::optional<search::SearchStatus> status;
    RouteCoverage coverage{RouteCoverage::NotSearched};
    RouteRefusal refusal{RouteRefusal::None};
    std::size_t examined{}, resource_rejected{}, resource_edges_filtered{};
    RouteRefusal hierarchy_refusal{RouteRefusal::None};
};

const char* route_search_error(const RouteSearchDiagnostics& search);

struct RoutePreviewResult {
    bool success{false};
    std::string error;
    std::vector<Route> routes;
    std::optional<search::SearchStatus> search_status{};
    std::size_t expanded{};
    RouteSearchDiagnostics search{};
};

class RouteGraph {
public:
    void clear();
    void add_node(const RouteNode& node);
    void add_edge(const RouteEdge& edge);

    std::uint64_t revision() const { return graph_revision; }
    std::uint64_t topology_revision() const { return topology_generation; }

    const std::vector<RouteNode>& nodes() const { return route_nodes; }
    const std::vector<RouteEdge>& edges() const { return route_edges; }

    const RouteNode* find_node(std::uint32_t node_id) const;
    // Диапазон действителен только до изменения топологии.
    std::span<const graph::EdgeId> outgoing_edges(std::uint32_t node_id) const;
    const RouteEdge* find_edge(graph::EdgeId id) const;
    bool set_edge_snapshot(graph::EdgeId id, bool open, bool allowed, double risk);
    bool set_edge_status(graph::EdgeId id, bool open, bool allowed);
    const RouteNode* find_node_by_beacon(std::uint32_t beacon_id) const;

private:
    std::vector<RouteNode> route_nodes;
    std::vector<RouteEdge> route_edges;
    std::vector<std::vector<graph::EdgeId>> outgoing_by_position;
    std::unordered_map<std::uint32_t, std::size_t> nodes_by_id;
    std::unordered_map<std::uint32_t, std::size_t> nodes_by_beacon;
    std::uint32_t next_edge_id{};
    std::uint64_t graph_revision{};
    std::uint64_t topology_generation{};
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
        std::size_t maximum_routes = 3,
        travel::Resources available = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max()},
        const std::function<bool(const RouteEdge&)>& allow_edge = {},
        search::SearchLimits limits = {},
        RouteSearchDiagnostics* diagnostics = nullptr,
        bool conservative = false
    ) const;
};

travel::Link travel_link(const RouteEdge& edge);
travel::Profile travel_profile(RouteCostMode mode);

struct NavigationNetwork {
    RouteGraph route_graph;
};

struct Galaxy {
    std::uint32_t id{0};
    std::string name;
    Vec2 universe_position_ly;
    std::vector<StarSystem> star_systems;
};

struct Universe {
    std::vector<Galaxy> galaxies;
    NavigationNetwork navigation_network;
};

} // namespace sim
