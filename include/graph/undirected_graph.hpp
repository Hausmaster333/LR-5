#pragma once

#include "containers/dense_storage.hpp"
#include "graph/traversal.hpp"
#include "graph/types.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace graph {

template <containers::DenseValue EdgeData = EmptyData, containers::DenseValue VertexData = EmptyData>
class UndirectedGraph {
    private:
        using EdgeIndex = std::uint32_t;

        struct Arc {
            VertexIndex to;
            EdgeIndex edge;
        };

        struct Endpoint {
            VertexIndex vertex;
            std::uint32_t position;
        };

        struct Edge {
            Endpoint from;
            Endpoint to;
            [[no_unique_address]] EdgeData data;
        };

        struct Vertex {
            [[no_unique_address]] VertexData data;
            std::vector<Arc> arcs;
            std::size_t loops = 0;

            explicit Vertex(VertexData&& new_data);
        };

        containers::DenseStorage<Vertex, VertexId> vertex_storage;
        containers::DenseStorage<Edge, EdgeId> edge_storage;

        void erase_arc(Endpoint endpoint);

    public:
        using EdgeDataType = EdgeData;
        using VertexDataType = VertexData;
        static constexpr bool is_directed = false;

        using Vertices = VertexTraversal<UndirectedGraph>;

        class Edges {
            private:
                friend class UndirectedGraph;

                const UndirectedGraph& graph;
                std::size_t position = 0;

                explicit Edges(const UndirectedGraph& source) noexcept;

            public:
                std::optional<EdgeView<EdgeData>> next();
        };

        class IndexedNeighbors {
            private:
                friend class UndirectedGraph;

                const UndirectedGraph& graph;
                const std::vector<Arc>& arcs;
                std::size_t position = 0;

                IndexedNeighbors(const UndirectedGraph& source, const Vertex& vertex) noexcept;

            public:
                std::optional<Neighbor<EdgeData, VertexIndex>> next();
        };

        using Neighbors = IdNeighbors<UndirectedGraph, IndexedNeighbors, EdgeData>;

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
        IndexedNeighbors neighbors_at(VertexIndex index) const;
        VertexIndex index_of(VertexId id) const;
        VertexId id_at(VertexIndex index) const;

        std::size_t degree(VertexId id) const;
        void clear() noexcept;
};

} // namespace graph

#include "graph/undirected_graph.tpp"
