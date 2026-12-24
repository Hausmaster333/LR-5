#pragma once

#include "graph/types.hpp"

#include <concepts>
#include <cstddef>
#include <optional>
#include <type_traits>

namespace graph {

template <class G>
concept IndexedAdjacency = requires (const std::remove_cvref_t<G>& graph, VertexId id, VertexIndex index) {
    typename std::remove_cvref_t<G>::EdgeDataType;
    { graph.vertex_count() } -> std::same_as<std::size_t>;
    { graph.index_of(id) } -> std::same_as<VertexIndex>;
    { graph.neighbors_at(index).next() } ->
        std::same_as<std::optional<Neighbor<typename std::remove_cvref_t<G>::EdgeDataType, VertexIndex>>>;
};

template <class G>
concept Graph = IndexedAdjacency<G> && requires (const std::remove_cvref_t<G>& graph, VertexId id, VertexIndex index) {
    { graph.edge_count() } -> std::same_as<std::size_t>;
    { graph.id_at(index) } -> std::same_as<VertexId>;
    { graph.vertices().next() } -> std::same_as<std::optional<VertexId>>;
    { graph.edges().next() } -> std::same_as<std::optional<EdgeView<typename std::remove_cvref_t<G>::EdgeDataType>>>;
    { graph.neighbors(id).next() } ->
        std::same_as<std::optional<Neighbor<typename std::remove_cvref_t<G>::EdgeDataType, VertexId>>>;
};

template <class G>
concept Directed = Graph<G> && std::same_as<decltype(std::remove_cvref_t<G>::is_directed), const bool>
    && std::remove_cvref_t<G>::is_directed;

template <class G>
concept Undirected = Graph<G> && std::same_as<decltype(std::remove_cvref_t<G>::is_directed), const bool>
    && !std::remove_cvref_t<G>::is_directed;

} // namespace graph
