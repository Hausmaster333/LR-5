#pragma once

#include "graph/concepts.hpp"
#include "graph/types.hpp"

#include <optional>
#include <vector>

namespace search {

template <graph::Graph G>
std::optional<std::vector<graph::EdgeId>> bfs(const G& graph, graph::VertexId from, graph::VertexId to);

template <graph::Graph G>
std::vector<graph::VertexId> dfs(const G& graph, graph::VertexId start);

} // namespace search

#include "search/graph_traversal.tpp"
