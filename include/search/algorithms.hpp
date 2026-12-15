#pragma once

#include "graph/concepts.hpp"
#include "graph/types.hpp"
#include "search/concepts.hpp"
#include "search/graph_search.hpp"
#include "search/search_solver.hpp"
#include "search/types.hpp"

#include <concepts>
#include <type_traits>

namespace search {

template <SearchProblem Problem>
using SolverFor = SearchSolver<typename std::remove_cvref_t<Problem>::Transition,
    typename std::remove_cvref_t<Problem>::Cost>;

template <SearchProblem Problem>
auto dijkstra(Problem&& problem, SearchLimits limits = {});

template <SearchProblem Problem>
requires requires (Problem& task, StateIndex index) { task.heuristic(index); }
auto a_star(Problem&& problem, SearchLimits limits = {});

template <SearchProblem Problem, class Heuristic>
requires std::invocable<Heuristic&, StateIndex>
auto a_star(Problem&& problem, Heuristic&& heuristic, SearchLimits limits = {});

template <graph::Graph G>
auto dijkstra(const G& graph, graph::VertexId from, graph::VertexId to, SearchLimits limits = {});

template <graph::Graph G, class Price>
requires std::invocable<Price&, const typename G::EdgeDataType&>
auto dijkstra(const G& graph, graph::VertexId from, graph::VertexId to, Price&& price, SearchLimits limits = {});

template <graph::Graph G, class Heuristic>
requires std::invocable<Heuristic&, StateIndex>
auto a_star(const G& graph, graph::VertexId from, graph::VertexId to,
    Heuristic&& heuristic, SearchLimits limits = {});

template <graph::Graph G, class Price, class Heuristic>
requires std::invocable<Price&, const typename G::EdgeDataType&> && std::invocable<Heuristic&, StateIndex>
auto a_star(const G& graph, graph::VertexId from, graph::VertexId to,
    Price&& price, Heuristic&& heuristic, SearchLimits limits = {});

} // namespace search

#include "search/algorithms.tpp"
