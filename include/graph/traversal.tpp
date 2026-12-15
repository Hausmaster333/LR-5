#pragma once

#include <utility>

namespace graph {

template <class G>
VertexTraversal<G>::VertexTraversal(const G& source) noexcept : graph(source) {}

template <class G>
std::optional<VertexId> VertexTraversal<G>::next() {
    if (position == graph.vertex_count()) {
        return std::nullopt;
    }
    return graph.id_at(static_cast<VertexIndex>(position++));
}

template <class G, class IndexedNeighbors, class EdgeData>
IdNeighbors<G, IndexedNeighbors, EdgeData>::IdNeighbors(const G& source, IndexedNeighbors neighbors)
    : graph(source), cursor(std::move(neighbors)) {}

template <class G, class IndexedNeighbors, class EdgeData>
std::optional<Neighbor<EdgeData, VertexId>> IdNeighbors<G, IndexedNeighbors, EdgeData>::next() {
    if (const auto next_edge = cursor.next()) {
        return Neighbor<EdgeData, VertexId>{next_edge->id, graph.id_at(next_edge->to), next_edge->data};
    }
    return std::nullopt;
}

} // namespace graph
