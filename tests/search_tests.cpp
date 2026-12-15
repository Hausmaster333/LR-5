#include "graph_test_support.hpp"

#include <graph/graph.hpp>
#include <search/search.hpp>

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <source_location>
#include <utility>
#include <vector>

namespace {

using graph::EdgeId;
using graph::VertexId;
using graph_tests::expect;
using search::GraphSearch;
using search::SearchLimits;
using search::SearchMetrics;
using search::SearchSolver;
using search::SearchStatus;
using search::StateIndex;
using search::a_star;
using search::dijkstra;

using Graph = graph::DirectedGraph<int>;
using Problem = GraphSearch<Graph>;

static_assert(search::SearchProblem<Problem> && search::SearchProblem<const Problem&>);
static_assert(!search::SearchProblem<Graph> && !search::SearchProblem<int>);
static_assert(std::same_as<Problem::Cost, int> && std::same_as<Problem::Transition, EdgeId>);

template <class G>
constexpr bool can_deduce_graph_search = requires (G&& graph, VertexId from, VertexId to) {
    GraphSearch(std::forward<G>(graph), from, to);
    GraphSearch(std::forward<G>(graph), from, to, [](int price) { return price; });
};

template <class P>
constexpr bool can_get_cursor = requires (P&& problem, StateIndex index) {
    std::forward<P>(problem).neighbors(index);
};

static_assert(can_deduce_graph_search<Graph&> && can_deduce_graph_search<const Graph&>);
static_assert(!can_deduce_graph_search<Graph> && !can_deduce_graph_search<const Graph>);
static_assert(!std::constructible_from<Problem, Graph&&, VertexId, VertexId>);
static_assert(!std::constructible_from<GraphSearch<const Graph&>, Graph&&, VertexId, VertexId>);
static_assert(can_get_cursor<Problem&> && can_get_cursor<const Problem&>);
static_assert(!can_get_cursor<Problem> && !can_get_cursor<const Problem>);

template <class Result>
void check(const Result& result, SearchStatus status, SearchMetrics metrics,
    std::source_location location = std::source_location::current()) {
    expect(result.status == status && result.is_found() == (status == SearchStatus::Found), "status", location);
    if (!result.is_found()) {
        expect(result.path.empty() && result.cost == 0, "empty failure result", location);
    }
    const auto& actual = result.metrics;
    expect(actual.expanded == metrics.expanded, "expanded", location);
    expect(actual.discovered == metrics.discovered, "discovered", location);
    expect(actual.transitions_checked == metrics.transitions_checked, "transitions checked", location);
    expect(actual.relaxations == metrics.relaxations, "relaxations", location);
    expect(actual.queue_pushes == metrics.queue_pushes, "pushes", location);
    expect(actual.queue_pops == metrics.queue_pops, "pops", location);
    expect(actual.peak_queue_size == metrics.peak_queue_size, "peak queue size", location);
}

void test_budget_and_metrics() {
    Graph graph;
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    const SearchLimits zero{.max_expansions = 0};
    const SearchLimits one{.max_expansions = 1};
    const SearchLimits two{.max_expansions = 2};
    const SearchMetrics initial{0, 1, 0, 0, 1, 1, 1};
    const auto self = dijkstra(graph, c, c, zero);
    check(self, SearchStatus::Found, initial);
    expect(self.cost == 0 && self.path.empty(), "nonzero start index is the goal");
    check(dijkstra(graph, a, b, one), SearchStatus::NoPath, {1, 1, 0, 0, 1, 1, 1});

    const auto ab = graph.add_edge(a, b, 5);
    const auto bc = graph.add_edge(b, c, 2);
    std::size_t calls = 0;
    const auto price = [&](int value) { ++calls; return value; };
    check(dijkstra(graph, a, b, price, zero), SearchStatus::BudgetExceeded, initial);
    expect(calls == 0, "no edge read at zero budget");
    const auto direct = dijkstra(graph, a, b, price, one);
    check(direct, SearchStatus::Found, {1, 2, 1, 1, 2, 2, 1});
    expect(direct.cost == 5 && direct.path == std::vector{ab} && calls == 1, "goal before limit");
    check(dijkstra(graph, a, c, one), SearchStatus::BudgetExceeded, {1, 2, 1, 1, 2, 2, 1});

    graph.remove_edge(bc);
    const auto cheaper = graph.add_edge(a, b, 1);
    check(dijkstra(graph, a, c, two), SearchStatus::NoPath, {2, 2, 2, 2, 3, 3, 2});
    const auto improved = dijkstra(graph, a, b, one);
    check(improved, SearchStatus::Found, {1, 2, 2, 2, 3, 2, 2});
    expect(improved.cost == 1 && improved.path == std::vector{cheaper}, "goal on pop, not discovery");
    graph.add_edge(a, c, -1);
    check(dijkstra(graph, a, c), SearchStatus::InvalidCost, {1, 2, 3, 2, 3, 1, 2});
    check(a_star(graph, a, c, [](StateIndex) { return -1; }), SearchStatus::InvalidCost, {});
    check(a_star(graph, a, c, [](StateIndex i) { return i == 0 ? 0 : -1; }),
        SearchStatus::InvalidCost, {1, 1, 1, 0, 1, 1, 1});
}

void test_zero_cycles_and_order() {
    Graph graph;
    const auto start = graph.add_vertex();
    const auto low = graph.add_vertex();
    const auto high = graph.add_vertex();
    const auto goal = graph.add_vertex();
    graph.add_edge(start, start, 0);
    const auto to_high = graph.add_edge(start, high, 1);
    const auto to_low = graph.add_edge(start, low, 1);
    graph.add_edge(start, low, 1);
    graph.add_edge(low, high, 0);
    graph.add_edge(high, low, 0);
    const auto low_goal = graph.add_edge(low, goal, 2);
    const auto high_goal = graph.add_edge(high, goal, 2);

    const auto route = dijkstra(graph, start, goal);
    check(route, SearchStatus::Found, {3, 4, 8, 3, 4, 4, 2});
    expect(route.cost == 3 && route.path == std::vector{to_low, low_goal}, "index, then first equal path");

    // У high больше индекс, но меньше g при равном приоритете g + h.
    graph.edge(to_high) = 0;
    graph.edge(high_goal) = 3;
    auto estimate = [&](StateIndex i) { return i == graph.index_of(high) ? 1 : 0; };
    const auto by_cost = a_star(graph, start, goal, estimate);
    expect(by_cost.cost == 2 && by_cost.path.front() == to_high && by_cost.path.back() == low_goal,
        "zero edge allows strict improvement");
}

void test_priority_tie() {
    Graph graph;
    const auto start = graph.add_vertex();
    const auto low = graph.add_vertex();
    const auto high = graph.add_vertex();
    const auto goal = graph.add_vertex();
    graph.add_edge(start, low, 2);
    const auto first = graph.add_edge(start, high, 1);
    graph.add_edge(low, goal, 1);
    const auto last = graph.add_edge(high, goal, 2);
    const auto h = [&](StateIndex i) { return i == graph.index_of(high) ? 1 : 0; };
    const auto result = a_star(graph, start, goal, h, {.max_expansions = 3});
    expect(result.cost == 3 && result.path == std::vector{first, last}, "cost breaks priority tie before index");
}

template <class G>
void test_graph_adapter() {
    G graph;
    const auto a = graph.add_vertex();
    const auto removed = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto expensive = graph.add_edge(a, b, 11);
    const auto cheap = graph.add_edge(a, b, 3);
    const auto loop = graph.add_edge(b, b, 0);
    const G& source = graph;
    const GraphSearch query(source, a, b);
    graph.remove_vertex(removed);
    const auto c = graph.add_vertex();
    expect(b.value != graph.index_of(b) && c.value != graph.index_of(c), "stable IDs differ from indices");
    const auto result = dijkstra(query);
    expect(result.is_found() && result.cost == 3 && result.path == std::vector{cheap}, "relocated target");
    const auto temporary_query = dijkstra(GraphSearch(source, a, b));
    expect(temporary_query.is_found() && temporary_query.cost == 3 && temporary_query.path == result.path,
        "an rvalue query is safe for a synchronous search");
    const auto reverse = dijkstra(source, b, a);
    if constexpr (graph::Directed<G>) {
        check(reverse, SearchStatus::NoPath, {1, 1, 1, 0, 1, 1, 1});
    } else {
        expect(reverse.is_found() && reverse.path == std::vector{cheap}, "same reverse edge ID");
    }
    graph.remove_edge(expensive);
    graph.remove_edge(loop);
    const auto next = graph.add_edge(b, c, 4);
    std::vector<VertexId> estimated;
    const auto path = a_star(source, a, c, [&](StateIndex index) {
        estimated.push_back(source.id_at(index));
        return 0;
    });
    expect(estimated == std::vector{a, b, c}, "heuristic receives current dense indices");
    expect(path.path == std::vector{cheap, next} && path.cost == 7, "relocated edge and endpoint");

    const VertexId unknown{9999};
    check(dijkstra(source, unknown, c), SearchStatus::InvalidQuery, {});
    check(dijkstra(source, a, unknown), SearchStatus::InvalidQuery, {});
    check(dijkstra(source, removed, removed), SearchStatus::InvalidQuery, {});
    check(a_star(source, a, removed, [](StateIndex) { return 0; }), SearchStatus::InvalidQuery, {});
    graph.remove_vertex(b);
    check(dijkstra(query), SearchStatus::InvalidQuery, {});
}

void test_price_function() {
    struct Fare {
        int time;
        double fee;
    };
    graph::DirectedGraph<Fare> graph;
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    const auto fast = graph.add_edge(a, b, {1, 3.5});
    const auto cheap = graph.add_edge(a, b, {2, 0.5});
    graph.add_edge(c, c, {-1, -1.0});
    const auto time = dijkstra(graph, a, b, &Fare::time);
    expect(time.path == std::vector{fast} && time.cost == 1, "price from member, isolated edge not scanned");
    const auto price = [](const Fare& fare) { return fare.fee; };
    const auto h = [](StateIndex) { return 0.0; };
    const auto fee = a_star(graph, a, b, price, h, {.max_expansions = 1});
    static_assert(std::same_as<decltype(fee.cost), double>);
    expect(fee.is_found() && fee.cost == 0.5 && fee.path == std::vector{cheap}, "projected cost and heuristic");
    const GraphSearch problem(graph, a, b, price);
    SearchSolver<EdgeId, double> solver;
    expect(solver.dijkstra(problem).path == fee.path && solver.a_star(problem, h).path == fee.path,
        "same projection on reusable solver");
}

} // namespace

int main() {
    return graph_tests::run([] {
        test_budget_and_metrics();
        test_zero_cycles_and_order();
        test_priority_tie();
        test_graph_adapter<graph::DirectedGraph<int>>();
        test_graph_adapter<graph::UndirectedGraph<int>>();
        test_price_function();
    });
}
