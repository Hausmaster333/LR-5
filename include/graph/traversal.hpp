#pragma once

#include "graph/types.hpp"

#include <cstddef>
#include <optional>

namespace graph {

template <class G>
class VertexTraversal {
    private:
        const G& graph;
        std::size_t position = 0;

    public:
        explicit VertexTraversal(const G& source) noexcept;
        std::optional<VertexId> next();
};

template <class G, class IndexedNeighbors, class EdgeData>
class IdNeighbors {
    private:
        const G& graph;
        IndexedNeighbors cursor;

    public:
        IdNeighbors(const G& source, IndexedNeighbors neighbors);
        std::optional<Neighbor<EdgeData, VertexId>> next();
};

} // namespace graph

#include "graph/traversal.tpp"
