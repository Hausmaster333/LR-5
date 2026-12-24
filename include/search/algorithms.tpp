#pragma once

#include "containers/binary_heap.hpp"

#include <algorithm>
#include <functional>
#include <optional>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>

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

template <graph::IndexedAdjacency G, class Price, class Filter>
requires std::invocable<Price&, const typename G::EdgeDataType&> && std::predicate<Filter&, graph::EdgeId>
auto yen(const G& graph, graph::VertexId from, graph::VertexId to, std::size_t k,
    Price&& get_price, Filter&& allow_edge, SearchLimits limits) {
    using Weight = std::remove_cvref_t<std::invoke_result_t<Price&, const typename G::EdgeDataType&>>;
    static_assert(std::is_arithmetic_v<Weight> && !std::same_as<Weight, bool>,
        "Yen requires a non-boolean numeric cost");

    YenResult<Weight> result;
    StateIndex start;
    StateIndex goal;
    try {
        start = graph.index_of(from);
        goal = graph.index_of(to);
    } catch (const std::out_of_range&) {
        result.status = YenStatus::InvalidQuery;
        return result;
    }
    const auto vertex_count = graph.vertex_count();
    if (start == invalid_index || goal == invalid_index || start >= vertex_count || goal >= vertex_count) {
        result.status = YenStatus::InvalidQuery;
        return result;
    }
    if (k == 0) {
        result.status = YenStatus::Complete;
        return result;
    }

    struct RouteStep {
        graph::EdgeId edge;
        StateIndex to;
        Weight weight;
    };
    struct Candidate {
        Weight cost;
        std::size_t sequence;
        std::vector<RouteStep> steps;

        bool operator<(const Candidate& other) const {
            if (cost != other.cost) return cost < other.cost;
            return sequence < other.sequence;
        }
    };
    using Neighbors = decltype(std::declval<const G&>().neighbors_at(graph::VertexIndex{}));

    struct Problem {
        using Transition = RouteStep;
        using Cost = Weight;
        using Step = SearchStep<Transition, Cost>;

        const G& source;
        Price& price;
        Filter& filter;
        const std::vector<bool>& excluded_vertices;
        const std::vector<graph::EdgeId>& excluded_edges;
        YenMetrics& metrics;
        StateIndex origin;
        StateIndex spur;
        StateIndex goal;
        Cost prefix;

        struct Cursor {
            const Problem& problem;
            Neighbors adjacent;
            bool seed;
            bool emitted_seed = false;

            Cursor(const Problem& query, StateIndex current)
                : problem(query), adjacent(query.source.neighbors_at(current)),
                  seed(query.seeded() && current == query.origin) {}

            std::optional<Step> next() {
                if (seed) {
                    if (std::exchange(emitted_seed, true)) return std::nullopt;
                    return Step{problem.spur, {{}, problem.spur, problem.prefix}, problem.prefix};
                }
                while (const auto edge = std::forward<Neighbors>(adjacent).next()) {
                    ++problem.metrics.edges_checked;
                    if (edge->to == invalid_index || edge->to >= problem.excluded_vertices.size()) {
                        return Step{invalid_index, {}, {}};
                    }
                    if (problem.excluded_vertices[edge->to]) continue;
                    if (std::binary_search(problem.excluded_edges.begin(), problem.excluded_edges.end(), edge->id,
                            [](graph::EdgeId left, graph::EdgeId right) { return left.value < right.value; })) {
                        continue;
                    }
                    if (!std::invoke(problem.filter, graph::EdgeId{edge->id})) continue;
                    const auto weight = std::invoke(problem.price, edge->data);
                    return Step{edge->to, {edge->id, edge->to, weight}, weight};
                }
                return std::nullopt;
            }
        };

        bool seeded() const { return prefix != Cost{}; }
        StateIndex start() const { return seeded() ? origin : spur; }
        bool is_goal(StateIndex index) const { return goal == index; }
        Cursor neighbors(StateIndex current) const { return Cursor(*this, current); }
    };

    const auto translate = [](SearchStatus status) {
        switch (status) {
            case SearchStatus::Found: return YenStatus::Complete;
            case SearchStatus::NoPath: return YenStatus::Exhausted;
            case SearchStatus::CostLimitReached: return YenStatus::CostLimitReached;
            case SearchStatus::BudgetExceeded: return YenStatus::BudgetExceeded;
            case SearchStatus::InvalidQuery: return YenStatus::InvalidQuery;
            case SearchStatus::InvalidCost: return YenStatus::InvalidCost;
        }
        return YenStatus::InvalidQuery;
    };
    const auto ids_of = [](const std::vector<RouteStep>& steps) {
        std::vector<graph::EdgeId> ids;
        ids.reserve(steps.size());
        for (const auto& step : steps) ids.push_back(step.edge);
        return ids;
    };
    const auto edge_less = [](graph::EdgeId left, graph::EdgeId right) { return left.value < right.value; };
    const auto path_less = [&](const std::vector<graph::EdgeId>& left, const std::vector<graph::EdgeId>& right) {
        return std::lexicographical_compare(left.begin(), left.end(), right.begin(), right.end(), edge_less);
    };

    std::vector<bool> excluded_vertices(vertex_count);
    std::vector<graph::EdgeId> excluded_edges;
    SearchSolver<RouteStep, Weight> solver;
    const auto solve = [&](StateIndex spur, Weight prefix) {
        // При ответвлении исходный старт уже запрещён; используем его для одного
        // технического шага с ценой префикса, не меняя арифметику Дейкстры.
        const Problem task{graph, get_price, allow_edge, excluded_vertices, excluded_edges,
            result.metrics, start, spur, goal, prefix};
        ++result.metrics.searches;
        auto found = solver.dijkstra(task, SearchLimits{limits.max_expansions - result.metrics.expanded});
        result.metrics.expanded += found.metrics.expanded;
        return found;
    };

    auto first = solve(start, Weight{});
    if (first.status != SearchStatus::Found) {
        result.status = translate(first.status);
        return result;
    }

    auto previous = std::move(first.path);
    result.routes.push_back({ids_of(previous), first.cost});
    if (k == 1) {
        result.status = YenStatus::Complete;
        return result;
    }

    std::set<std::vector<graph::EdgeId>, decltype(path_less)> seen(path_less);
    seen.insert(result.routes.front().path);
    containers::BinaryMinHeap<Candidate> candidates;
    bool cost_limit_seen = false;
    while (result.routes.size() < k) {
        std::fill(excluded_vertices.begin(), excluded_vertices.end(), false);
        auto spur = start;
        Weight prefix{};
        for (std::size_t split = 0; split < previous.size(); ++split) {
            const auto root_end = previous.begin() + static_cast<std::ptrdiff_t>(split);
            excluded_edges.clear();
            for (const auto& route : result.routes) {
                if (route.path.size() > split && std::equal(previous.begin(), root_end, route.path.begin(),
                        [](const RouteStep& step, graph::EdgeId id) { return step.edge == id; })) {
                    excluded_edges.push_back(route.path[split]);
                }
            }
            std::sort(excluded_edges.begin(), excluded_edges.end(), edge_less);

            const auto suffix = solve(spur, prefix);
            if (suffix.status == SearchStatus::Found) {
                // Технический переход уже учтён в цене, но не является ребром пути.
                const auto suffix_start = suffix.path.begin() + (prefix != Weight{} ? 1 : 0);
                std::vector<RouteStep> steps;
                steps.reserve(split + static_cast<std::size_t>(suffix.path.end() - suffix_start));
                steps.insert(steps.end(), previous.begin(), root_end);
                steps.insert(steps.end(), suffix_start, suffix.path.end());
                if (seen.insert(ids_of(steps)).second) {
                    candidates.push({suffix.cost, seen.size(), std::move(steps)});
                    result.metrics.peak_candidates = std::max(result.metrics.peak_candidates, candidates.size());
                }
            } else if (suffix.status == SearchStatus::CostLimitReached) {
                cost_limit_seen = true;
            } else if (suffix.status != SearchStatus::NoPath) {
                result.status = translate(suffix.status);
                if (result.status != YenStatus::BudgetExceeded) result.routes.clear();
                return result;
            }

            excluded_vertices[spur] = true;
            spur = previous[split].to;
            // Это префикс уже принятого пути: каждый его шаг проверила Дейкстра.
            prefix = static_cast<Weight>(prefix + previous[split].weight);
        }

        if (candidates.empty()) {
            result.status = cost_limit_seen ? YenStatus::CostLimitReached : YenStatus::Exhausted;
            return result;
        }
        auto candidate = candidates.pop();
        previous = std::move(candidate.steps);
        result.routes.push_back({ids_of(previous), candidate.cost});
    }
    result.status = YenStatus::Complete;
    return result;
}

template <graph::IndexedAdjacency G, class Price>
requires std::invocable<Price&, const typename G::EdgeDataType&>
auto yen(const G& graph, graph::VertexId from, graph::VertexId to, std::size_t k,
    Price&& get_price, SearchLimits limits) {
    return yen(graph, from, to, k, std::forward<Price>(get_price), [](graph::EdgeId) { return true; }, limits);
}

template <graph::IndexedAdjacency G>
auto yen(const G& graph, graph::VertexId from, graph::VertexId to, std::size_t k, SearchLimits limits) {
    return yen(graph, from, to, k, std::identity{}, limits);
}

} // namespace search
