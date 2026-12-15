#include "graph_test_support.hpp"

#include <graph/graph.hpp>
#include <search/search.hpp>

#include <cmath>
#include <concepts>
#include <cstdint>
#include <limits>
#include <vector>

namespace {

using graph::EdgeId;
using graph_tests::expect;
using search::GraphSearch;
using search::SearchSolver;
using search::SearchStatus;
using search::StateIndex;
using search::a_star;
using search::dijkstra;

template <class Cost>
void test_limits() {
    constexpr Cost maximum = std::numeric_limits<Cost>::max();
    graph::DirectedGraph<Cost> graph;
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    const auto isolated = graph.add_vertex();
    const auto ab = graph.add_edge(a, b, maximum);
    const auto bc = graph.add_edge(b, c, Cost{});
    const GraphSearch query(graph, a, c);
    SearchSolver<EdgeId, Cost> solver;
    const auto valid = dijkstra(query);
    static_assert(std::same_as<decltype(valid.cost), Cost>);
    expect(valid.is_found() && valid.cost == maximum && valid.path == std::vector{ab, bc},
        "max is a valid cost, including a zero-cost extension");
    graph.edge(ab) = maximum - 1;
    graph.edge(bc) = 1;
    if constexpr (std::integral<Cost>) {
        expect(solver.dijkstra(query).is_found(), "exact sum at type limit");
    }

    graph.edge(ab) = maximum;
    const auto rejected = solver.dijkstra(query, {2});
    expect(rejected.status == SearchStatus::CostLimitReached && rejected.path.empty() && rejected.cost == 0,
        "max plus one exceeds the cost range");
    const auto& metrics = rejected.metrics;
    expect(metrics.expanded == 2 && metrics.discovered == 2 && metrics.transitions_checked == 2
        && metrics.relaxations == 1 && metrics.queue_pushes == 2 && metrics.queue_pops == 2
        && metrics.peak_queue_size == 1, "overflow skips only the current transition");
    expect(solver.dijkstra(GraphSearch(graph, a, isolated)).status == SearchStatus::CostLimitReached,
        "overflow in dead branch is still recorded");

    graph.edge(ab) = 1;
    graph.edge(bc) = maximum;
    expect(solver.dijkstra(query).status == SearchStatus::CostLimitReached, "one plus max");
    graph.edge(bc) = 0;
    expect(solver.dijkstra(GraphSearch(graph, a, isolated)).status == SearchStatus::NoPath,
        "overflow flag cleared");
    const auto self = solver.dijkstra(GraphSearch(graph, b, b), {0});
    expect(self.is_found() && self.cost == 0 && self.path.empty(), "start in goal after no path");

    graph.edge(ab) = 2;
    graph.edge(bc) = 1;
    const auto direct = graph.add_edge(a, c, 5);
    const auto best = solver.dijkstra(query);
    expect(best.cost == 3 && best.path == std::vector{ab, bc}, "same topology, different cost types");
    if constexpr (std::signed_integral<Cost> || std::floating_point<Cost>) {
        graph.edge(ab) = -1;
        expect(solver.dijkstra(query).status == SearchStatus::InvalidCost, "negative edge");
    }
    graph.edge(ab) = 1;
    graph.edge(bc) = maximum;
    const auto alternative = solver.dijkstra(query);
    expect(alternative.cost == 5 && alternative.path == std::vector{direct}, "another branch can still win");
}

void test_small_unsigned() {
    graph::DirectedGraph<std::uint8_t> graph;
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    graph.add_edge(a, b, 200);
    const auto bc = graph.add_edge(b, c, 100);
    const GraphSearch problem(graph, a, c);
    const auto overflow = dijkstra(problem, {2});
    expect(overflow.status == SearchStatus::CostLimitReached, "200 plus 100 cannot fit");
    const auto direct = graph.add_edge(a, c, 250);
    const auto route = dijkstra(problem);
    expect(route.is_found() && route.cost == 250 && route.path == std::vector{direct}, "alternate 250 route");
    const auto budget = dijkstra(problem, {1});
    expect(budget.status == SearchStatus::BudgetExceeded && budget.cost == 0 && budget.path.empty(),
        "no partial optimum at budget exhaustion");

    const auto spare = graph.add_vertex();
    const auto pending = graph.add_edge(a, spare, 220);
    const auto interrupted = dijkstra(problem, {2});
    expect(interrupted.status == SearchStatus::BudgetExceeded && interrupted.metrics.transitions_checked == 4,
        "budget still applies after skipping an overflowing branch");
    graph.remove_edge(pending);
    graph.remove_edge(bc);
    const auto h = [&](StateIndex i) { return i == graph.index_of(b) ? 100 : 0; };
    const auto saturated = a_star(problem, h);
    expect(saturated.is_found() && saturated.cost == 250 && saturated.metrics.expanded == 1,
        "priority over 255 saturates instead of wrapping");
    const auto wide = a_star(problem, [&](StateIndex i) { return i == graph.index_of(b) ? 256 : 0; });
    expect(wide.is_found() && wide.metrics.expanded == 1, "clamp before narrowing an integer heuristic");
    graph.remove_edge(direct);
    const auto dead = a_star(problem, h);
    expect(dead.status == SearchStatus::NoPath && dead.metrics.expanded == 2,
        "priority overflow neither removes a state nor sets path overflow");
    for (double invalid : {-0.25, std::nan(""), std::numeric_limits<double>::infinity()}) {
        const auto result = a_star(problem, [=](StateIndex) { return invalid; });
        expect(result.status == SearchStatus::InvalidCost && result.metrics.queue_pushes == 0,
            "validate before floating to unsigned conversion");
    }
    const auto negative = a_star(problem, [](StateIndex) { return -1; });
    expect(negative.status == SearchStatus::InvalidCost, "negative signed heuristic for unsigned cost");
}

void test_precision() {
    graph::DirectedGraph<std::uint64_t> graph;
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    constexpr auto big = std::uint64_t{1} << 53;
    graph.add_edge(a, b, big + 1);
    const auto cheap = graph.add_edge(a, b, big);
    const auto result = dijkstra(graph, a, b);
    expect(result.cost == big && result.path == std::vector{cheap}, "no rounding of adjacent 64-bit costs");
    const auto very_large = [&](StateIndex index) {
        return index == graph.index_of(b) ? std::ldexp(1.0, 64) : 0.0;
    };
    expect(a_star(graph, a, c, very_large).status == SearchStatus::NoPath, "2^64 is not cast to uint64_t");
}

void test_floating_values() {
    graph::DirectedGraph<double> graph;
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    graph.add_edge(a, c, 1.0);
    const auto ab = graph.add_edge(a, b, 0.25);
    const auto bc = graph.add_edge(b, c, 0.25);
    const GraphSearch query(graph, a, c);
    SearchSolver<EdgeId, double> solver;
    const auto fractional = solver.dijkstra(query);
    expect(fractional.path == std::vector{ab, bc} && fractional.cost == 0.5, "fractional path");
    constexpr auto infinity = std::numeric_limits<double>::infinity();
    for (double invalid : {-1.0, infinity, -infinity, std::nan("")}) {
        graph.edge(ab) = invalid;
        const auto bad_edge = solver.dijkstra(query);
        expect(bad_edge.status == SearchStatus::InvalidCost && bad_edge.metrics.transitions_checked == 2
            && bad_edge.metrics.queue_pushes == 2, "invalid weight checked before enqueue");
        graph.edge(ab) = 0.25;
        const auto bad_estimate = solver.a_star(query, [&](StateIndex i) {
            return i == graph.index_of(b) ? invalid : 0.0;
        });
        expect(bad_estimate.status == SearchStatus::InvalidCost && bad_estimate.metrics.queue_pushes == 2
            && bad_estimate.path.empty() && bad_estimate.cost == 0, "invalid estimate");
        expect(solver.dijkstra(query).cost == 0.5, "recovery after invalid value");
    }
}

} // namespace

int main() {
    return graph_tests::run([] {
        test_limits<std::int8_t>();
        test_limits<std::uint8_t>();
        test_limits<int>();
        test_limits<std::int64_t>();
        test_limits<std::uint64_t>();
        test_limits<float>();
        test_limits<double>();
        test_limits<long double>();
        test_small_unsigned();
        test_precision();
        test_floating_values();
    });
}
