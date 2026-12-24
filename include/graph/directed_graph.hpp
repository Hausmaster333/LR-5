#pragma once

#include "containers/dense_storage.hpp"
#include "graph/traversal.hpp"
#include "graph/types.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <type_traits>
#include <vector>
#include <ranges>
#include <span>

namespace graph {

template <containers::DenseValue EdgeData = EmptyData, containers::DenseValue VertexData = EmptyData>
class DirectedGraph {
    private:
        // Если перенос данных вершины бросает, при росте нужна её полная копия.
        static_assert(std::is_nothrow_move_constructible_v<VertexData>
            || std::is_copy_constructible_v<EdgeData>,
            "DirectedGraph needs copyable edge data when moving vertex data can throw");

        struct Edge {
            EdgeId id;
            VertexIndex to;
            [[no_unique_address]] EdgeData data;
        };

        struct Vertex {
            [[no_unique_address]] VertexData data;
            std::vector<Edge> outgoing;
            std::vector<EdgeId> incoming;

            explicit Vertex(VertexData&& new_data);
            Vertex(const Vertex&) requires (std::is_copy_constructible_v<VertexData>
                && std::is_copy_constructible_v<EdgeData>) = default;
            Vertex(Vertex&&) = default;
            Vertex& operator=(Vertex&&) = default;
        };

        struct EdgeLocation {
            VertexId from;
            std::uint32_t position;
        };

        static constexpr auto invalid_position = std::numeric_limits<std::uint32_t>::max();
        containers::DenseStorage<Vertex, VertexId> vertex_storage;
        std::vector<EdgeLocation> edge_locations;
        std::size_t live_edges = 0;

        const EdgeLocation& location_of(EdgeId id) const;

    public:
        using EdgeDataType = EdgeData;
        using VertexDataType = VertexData;
        static constexpr bool is_directed = true;

        using Vertices = VertexTraversal<DirectedGraph>;

        class Edges {
            private:
                friend class DirectedGraph;

                const DirectedGraph& graph;
                std::size_t vertex_position = 0;
                std::size_t edge_position = 0;

                explicit Edges(const DirectedGraph& source) noexcept;

            public:
                std::optional<EdgeView<EdgeData>> next();
        };

        class IndexedNeighbors {
            private:
                friend class DirectedGraph;

                const std::vector<Edge>& outgoing;
                std::size_t position = 0;

                explicit IndexedNeighbors(const Vertex& vertex) noexcept;

            public:
                std::optional<Neighbor<EdgeData, VertexIndex>> next();
        };

        using Neighbors = IdNeighbors<DirectedGraph, IndexedNeighbors, EdgeData>;

        VertexId add_vertex(VertexData data = {});
        void remove_vertex(VertexId id);
        VertexData& vertex(VertexId id);
        const VertexData& vertex(VertexId id) const;
        bool contains_vertex(VertexId id) const noexcept;
        std::size_t vertex_count() const noexcept;

        EdgeId add_edge(VertexId from, VertexId to, EdgeData data = {});
        void remove_edge(EdgeId id);
        EdgeData& edge(EdgeId id);
        const EdgeData& edge(EdgeId id) const;
        bool contains_edge(EdgeId id) const noexcept;
        std::size_t edge_count() const noexcept;
        Endpoints endpoints(EdgeId id) const;

        Vertices vertices() const noexcept;
        Edges edges() const noexcept;
        Neighbors neighbors(VertexId id) const;
        // Порядок совпадает с neighbors_at, ссылки живут до изменения топологии.
        auto outgoing_data(std::optional<VertexId> id) const {
            std::span<const Edge> records;
            if (id) records = vertex_storage.get(*id).outgoing;
            return records | std::views::transform(&Edge::data);
        }
        IndexedNeighbors neighbors_at(VertexIndex index) const;
        VertexIndex index_of(VertexId id) const;
        VertexId id_at(VertexIndex index) const;

        std::size_t in_degree(VertexId id) const;
        std::size_t out_degree(VertexId id) const;
        void clear() noexcept;
};

} // namespace graph

#include "graph/directed_graph.tpp"
