#pragma once

#include <functional>

namespace search {

template <SearchProblem Problem>
auto dijkstra(Problem&& problem, SearchLimits limits) {
    return SolverFor<Problem>{}.dijkstra(problem, limits);
}

template <SearchProblem Problem>
requires requires (Problem& task, StateIndex index) { task.heuristic(index); }
auto a_star(Problem&& problem, SearchLimits limits) {
    return SolverFor<Problem>{}.a_star(problem, limits);
}

template <SearchProblem Problem, class Heuristic>
requires std::invocable<Heuristic&, StateIndex>
auto a_star(Problem&& problem, Heuristic&& heuristic, SearchLimits limits) {
    return SolverFor<Problem>{}.a_star(problem, heuristic, limits);
}

template <graph::Graph G>
auto dijkstra(const G& graph, graph::VertexId from, graph::VertexId to, SearchLimits limits) {
    return dijkstra(GraphSearch{graph, from, to}, limits);
}

template <graph::Graph G, class Price>
requires std::invocable<Price&, const typename G::EdgeDataType&>
auto dijkstra(const G& graph, graph::VertexId from, graph::VertexId to, Price&& price, SearchLimits limits) {
    return dijkstra(GraphSearch{graph, from, to, std::ref(price)}, limits);
}

template <graph::Graph G, class Heuristic>
requires std::invocable<Heuristic&, StateIndex>
auto a_star(const G& graph, graph::VertexId from, graph::VertexId to, Heuristic&& heuristic, SearchLimits limits) {
    return a_star(GraphSearch{graph, from, to}, heuristic, limits);
}

template <graph::Graph G, class Price, class Heuristic>
requires std::invocable<Price&, const typename G::EdgeDataType&> && std::invocable<Heuristic&, StateIndex>
auto a_star(const G& graph, graph::VertexId from, graph::VertexId to,
    Price&& price, Heuristic&& heuristic, SearchLimits limits) {
    return a_star(GraphSearch{graph, from, to, std::ref(price)}, heuristic, limits);
}

} // namespace search
