#pragma once

#include "travel/model.hpp"
#include "graph/types.hpp"
#include <cstdint>
#include <cstddef>
#include <unordered_map>
#include <vector>
#include <span>
#include <string>
#include <optional>

namespace sim {

enum class RouteEdgeType {
    Standard,
    Express,
    Safe,
    Risky,
    Interstellar,
    Intergalactic
};

struct RouteNode {
    std::uint32_t id{0};
    std::uint32_t beacon_id{0};
};

struct WarpConditions {
    double gate_integrity{1};
    double stability{1};
    double storm{};

    bool valid(bool gate) const noexcept {
        return gate_integrity >= 0 && gate_integrity <= 1 && (gate || gate_integrity == 1) &&
            stability >= 0 && stability <= 1 && storm >= 0 && storm <= 1;
    }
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
    WarpConditions conditions{};

    bool open() const noexcept {
        return available && (!gate_id || conditions.gate_integrity > 0);
    }

    double hazard() const noexcept {
        return risk + (gate_id ? 1 - conditions.gate_integrity : 0) +
            (1 - conditions.stability) + conditions.storm;
    }
};

class RouteGraph {
    friend struct WorldGeometryFixture;
public:
    void clear();
    void add_node(const RouteNode& node);
    void add_edge(const RouteEdge& edge);
    RouteGraph subset(std::span<const graph::EdgeId> selected) const;

    std::uint64_t revision() const { return graph_revision; }
    std::uint64_t topology_revision() const { return topology_generation; }

    const std::vector<RouteNode>& nodes() const { return route_nodes; }
    const std::vector<RouteEdge>& edges() const { return route_edges; }

    const RouteNode* find_node(std::uint32_t node_id) const;
    // Диапазон действителен только до изменения топологии.
    std::span<const graph::EdgeId> outgoing_edges(std::uint32_t node_id) const;
    const RouteEdge* find_edge(graph::EdgeId id) const;
    bool set_edge_snapshot(graph::EdgeId id, bool open, bool allowed, double risk);
    bool set_conditions(graph::EdgeId id, WarpConditions conditions);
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

travel::Link travel_link(const RouteEdge& edge);

} // namespace sim
