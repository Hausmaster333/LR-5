#pragma once

#include "travel/model.hpp"
#include "graph/directed_graph.hpp"
#include <functional>
#include <memory>
#include <unordered_set>
#include <ranges>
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
    double stability{1};
    double storm{};

    bool valid() const noexcept {
        return stability >= 0 && stability <= 1 && storm >= 0 && storm <= 1;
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
    std::uint32_t departure_gate_id{};
    std::uint32_t arrival_gate_id{};
    travel::Resources travel_use;
    WarpConditions conditions{};

    double hazard() const noexcept {
        return risk + (1 - conditions.stability) + conditions.storm;
    }
};

class NavigationNetwork {
        friend struct WorldGeometryFixture;
        friend class Simulation;
    public:
        NavigationNetwork() = default;
        NavigationNetwork(const NavigationNetwork& other);
        NavigationNetwork& operator=(const NavigationNetwork& other);
        NavigationNetwork(NavigationNetwork&&) noexcept = default;
        NavigationNetwork& operator=(NavigationNetwork&&) noexcept = default;

        void clear();
        void add_node(const RouteNode& node);
        void add_edge(const RouteEdge& edge);
        NavigationNetwork subset(std::span<const graph::EdgeId> selected) const;

        std::uint64_t revision() const { return graph_revision; }
        std::uint64_t topology_revision() const { return topology_generation; }

        using Topology = graph::DirectedGraph<graph::EdgeId, RouteNode>;
        auto nodes() const {
            return std::views::iota(graph::VertexIndex{}, static_cast<graph::VertexIndex>(topology->vertex_count()))
                | std::views::transform([this](auto index) -> const RouteNode& {
                    return topology->vertex(topology->id_at(index));
                });
        }
        graph::VertexIndex index_of(std::uint32_t node) const {
            return topology->index_of(nodes_by_id.at(node));
        }
        auto neighbors_at(graph::VertexIndex index) const { return topology->neighbors_at(index); }
        const std::vector<RouteEdge>& edges() const { return route_edges; }

        const RouteNode* find_node(std::uint32_t node_id) const;
        // Диапазон действителен только до изменения топологии.
        auto outgoing_edges(std::uint32_t node_id) const {
            const auto it = nodes_by_id.find(node_id);
            return topology->outgoing_data(it == nodes_by_id.end() ? std::nullopt : std::optional{it->second});
        }
        const RouteEdge* find_edge(graph::EdgeId id) const;
        bool set_edge_snapshot(graph::EdgeId id, bool open, bool allowed, double risk);
        bool set_conditions(graph::EdgeId id, WarpConditions conditions);
        bool set_edge_status(graph::EdgeId id, bool open, bool allowed);
        const RouteNode* find_node_by_beacon(std::uint32_t beacon_id) const;

    private:
        std::unique_ptr<Topology> topology = std::make_unique<Topology>();
        // Плотные записи в порядке публикации. В частичной карте ID мира могут иметь пропуски.
        std::vector<RouteEdge> route_edges;
        std::unordered_map<std::uint32_t, graph::VertexId> nodes_by_id;
        std::unordered_map<std::uint32_t, graph::VertexId> nodes_by_beacon;
        std::uint32_t next_edge_id{};
        std::uint64_t graph_revision{};
        std::uint64_t topology_generation{};
};

travel::Link travel_link(const RouteEdge& edge);

// Заимствует сеть и сведения на время синхронного поиска. Не хранится в плане.
struct NavigationView {
    const NavigationNetwork& network;
    std::function<bool(const RouteEdge&, travel::Link&)> evaluate;
    std::optional<std::unordered_set<std::uint32_t>> visible_nodes;
    std::function<bool(std::uint32_t, std::uint32_t)> free_passage;

    NavigationView(const NavigationNetwork& source) : network(source) {}
    NavigationView(const NavigationNetwork&&) = delete;

    const RouteNode* find_node_by_beacon(std::uint32_t beacon) const {
        const auto* node = network.find_node_by_beacon(beacon);
        return node && (!visible_nodes || visible_nodes->contains(node->id)) ? node : nullptr;
    }

    std::optional<travel::Link> link(const RouteEdge& edge) const {
        if (visible_nodes && (!visible_nodes->contains(edge.from_node_id) ||
            !visible_nodes->contains(edge.to_node_id))) return std::nullopt;
        auto result = travel_link(edge);
        if (evaluate && !evaluate(edge, result)) return std::nullopt;
        return result;
    }
};

} // namespace sim
