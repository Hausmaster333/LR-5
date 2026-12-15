#include "graph_test_support.hpp"

#include <graph/graph.hpp>
#include <search/search.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using graph::EdgeId;
using graph_tests::expect;
using graph_tests::expect_throws;
using search::GraphSearch;
using search::SearchLimits;
using search::SearchSolver;
using search::SearchStatus;
using search::SearchStep;
using search::StateIndex;
using search::a_star;
using search::dijkstra;

using Graph = graph::DirectedGraph<int>;
using Problem = GraphSearch<Graph>;

template <class P>
constexpr bool has_implicit_estimate = requires (P& problem, SearchSolver<EdgeId, int>& solver, SearchLimits limit) {
    a_star(problem);
    a_star(problem, limit);
    solver.a_star(problem);
    solver.a_star(problem, limit);
};

struct EstimatedPath : Problem {
    using Problem::Problem;

    int calls = 0;
    int heuristic(StateIndex index) {
        ++calls;
        return index == 0 ? 2 : 0;
    }
};

static_assert(!has_implicit_estimate<Problem> && has_implicit_estimate<EstimatedPath>);

void test_heuristic_selection() {
    Graph graph;
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    const auto ab = graph.add_edge(a, b, 2);
    const auto bc = graph.add_edge(b, c, 3);
    const std::vector correct{ab, bc};
    EstimatedPath problem(graph, a, c);
    const SearchLimits limit{.max_expansions = 2};
    SearchSolver<EdgeId, int> solver;
    int calls = 0;
    auto h = [&](StateIndex index) {
        ++calls;
        return index == 1 ? 3 : 0;
    };
    const auto verify = [&](const auto& result) {
        expect(result.is_found() && result.cost == 5 && result.path == correct, "unique optimum of chain");
    };

    verify(dijkstra(problem));
    verify(dijkstra(problem, limit));
    verify(solver.dijkstra(problem));
    verify(solver.dijkstra(problem, limit));
    expect(problem.calls == 0, "Dijkstra ignores built-in heuristic");
    verify(a_star(problem, h));
    verify(a_star(problem, h, limit));
    verify(solver.a_star(problem, h));
    verify(solver.a_star(problem, h, limit));
    expect(problem.calls == 0 && calls == 12, "external heuristic has priority");
    verify(a_star(problem));
    verify(a_star(problem, limit));
    verify(solver.a_star(problem));
    verify(solver.a_star(problem, limit));
    expect(problem.calls == 12 && calls == 12, "only built-in heuristic called");
    expect(a_star(problem, SearchLimits{1}).status == SearchStatus::BudgetExceeded, "limit not a heuristic");
    expect(solver.a_star(problem, h, {1}).status == SearchStatus::BudgetExceeded, "custom A* obeys budget");

    const Problem plain(graph, a, c);
    verify(dijkstra(plain));
    verify(a_star(plain, h));
}

void test_reopening() {
    Graph graph;
    const auto start = graph.add_vertex();
    const auto first = graph.add_vertex();
    const auto second = graph.add_vertex();
    const auto goal = graph.add_vertex();
    graph.add_edge(start, first, 3);
    const auto a = graph.add_edge(start, second, 1);
    const auto b = graph.add_edge(second, first, 1);
    const auto c = graph.add_edge(first, goal, 2);
    // h(second) = 3 допустима, но больше 1 + h(first).
    const auto h = [&](StateIndex index) { return index == graph.index_of(second) ? 3 : 0; };
    const auto result = a_star(graph, start, goal, h);
    expect(result.is_found() && result.cost == 4 && result.path == std::vector{a, b, c}, "improved goal");
    const auto& m = result.metrics;
    expect(m.expanded == 4 && m.discovered == 4 && m.transitions_checked == 5
        && m.relaxations == 5 && m.queue_pushes == 6 && m.queue_pops == 5 && m.peak_queue_size == 2,
        "an expanded state is reopened once");
    expect(a_star(graph, start, goal, h, {3}).status == SearchStatus::BudgetExceeded,
        "reopening also spends an expansion");
}

struct ImplicitTask {
    using Transition = std::unique_ptr<StateIndex>;
    using Cost = int;

    std::vector<StateIndex> states{0};
    StateIndex stop = 128;
    int visits = 0;

    struct Cursor {
        ImplicitTask& task;
        StateIndex source;
        unsigned option = 0;

        std::optional<SearchStep<Transition, Cost>> next() {
            if (option == 3) return std::nullopt;
            // Запоминаем значение, не ссылку: при росте меняется адрес массива.
            const auto next_state = task.states[source] + 1;
            if (next_state == task.states.size()) task.states.push_back(next_state);
            constexpr std::array costs{9, 4, 1};
            const auto cost = costs[option++];
            auto action = std::make_unique<StateIndex>(10 * source + option);
            return SearchStep<Transition, Cost>{next_state, std::move(action), cost};
        }
    };

    StateIndex start() const { return 0; }
    bool is_goal(StateIndex index) const { return states.at(index) >= stop; }
    Cursor neighbors(StateIndex index) {
        ++visits;
        return Cursor{*this, index};
    }
};

static_assert(search::SearchProblem<ImplicitTask> && !search::SearchProblem<const ImplicitTask>);

void test_implicit_task() {
    ImplicitTask task;
    SearchSolver<ImplicitTask::Transition, int> solver;
    expect(solver.dijkstra(task, {0}).status == SearchStatus::BudgetExceeded && task.visits == 0,
        "zero budget does not request neighbors");
    const auto result = solver.dijkstra(task);
    expect(result.is_found() && result.cost == 128 && result.path.size() == 128, "generated states");
    expect(result.metrics.discovered == 129 && result.metrics.expanded == 128
        && result.metrics.relaxations == 384 && result.metrics.transitions_checked == 384,
        "three actions per state, one discovery per index");
    for (StateIndex i = 0; i < task.stop; ++i) {
        expect(*result.path[i] == 10 * i + 3, "cheapest action with the same effect");
    }
    task.stop = 3;
    const auto next = solver.a_star(task, [](StateIndex) { return 0; });
    expect(next.is_found() && next.cost == 3 && next.metrics.discovered == 4 && *next.path.back() == 23,
        "reused records after dynamic growth");
    expect(*result.path.back() == 1273, "owned transition survives reuse");
}

void test_borrowed_cursor() {
    struct Task {
        using Transition = int;
        using Cost = int;

        struct Cursor {
            bool done = false;
            Cursor() = default;
            Cursor(const Cursor&) = delete;
            std::optional<SearchStep<int, int>> next() & {
                if (done) return std::nullopt;
                done = true;
                return SearchStep<int, int>{1, 42, 3};
            }
        } cursor;

        StateIndex start() const { return 0; }
        bool is_goal(StateIndex i) const { return i == 1; }
        Cursor& neighbors(StateIndex) { return cursor; }
    };
    Task task;
    const auto result = a_star(task, [](StateIndex&&) { return 0; });
    expect(result.is_found() && result.path == std::vector{42} && task.cursor.done,
        "noncopyable borrowed cursor and by-value state index");
}

void test_invalid_indices() {
    struct Malformed {
        using Transition = int;
        using Cost = int;
        StateIndex initial;
        StateIndex start() const { return initial; }
        bool is_goal(StateIndex) const { return false; }
        Malformed neighbors(StateIndex) const { return *this; }
        std::optional<SearchStep<int, int>> next() { return SearchStep<int, int>{search::invalid_index, 1, 0}; }
    };
    const auto bad_start = dijkstra(Malformed{search::invalid_index});
    expect(bad_start.status == SearchStatus::InvalidQuery && bad_start.metrics.queue_pushes == 0,
        "reserved start index");
    const auto bad_step = dijkstra(Malformed{1});
    expect(bad_step.status == SearchStatus::InvalidQuery && bad_step.metrics.transitions_checked == 1,
        "reserved destination index");
}

void test_reuse_and_lifetime() {
    Graph graph;
    const auto start = graph.add_vertex();
    const auto goal = graph.add_vertex();
    const auto direct = graph.add_edge(start, goal, 1);
    for (int i = 0; i < 2048; ++i) graph.add_edge(start, graph.add_vertex(), 2 + i);
    const Problem large(graph, start, goal);
    Graph small;
    const auto a = small.add_vertex();
    const auto b = small.add_vertex();
    const auto edge = small.add_edge(a, b, 6);
    const Problem good(small, a, b);
    const Problem bad(small, b, graph::VertexId{123});
    const auto h = [](StateIndex) { return 0; };
    const auto fresh = a_star(good, h);
    const auto saved = [&] {
        SearchSolver<EdgeId, int> solver;
        const auto first = solver.dijkstra(large);
        expect(first.metrics.peak_queue_size == 2049 && first.metrics.queue_pops == 2, "large pending queue");
        const auto verify = [&] {
            const auto actual = solver.a_star(good, h);
            expect(actual.is_found() && actual.path == fresh.path && actual.cost == fresh.cost
                && actual.metrics.discovered == 2 && actual.metrics.queue_pops == 2
                && actual.metrics.peak_queue_size == 1, "same as fresh solver");
        };
        verify();
        expect(solver.dijkstra(large, {0}).status == SearchStatus::BudgetExceeded, "budget abort");
        verify();
        expect(solver.dijkstra(bad).status == SearchStatus::InvalidQuery, "bad query");
        verify();
        small.edge(edge) = -2;
        expect(solver.dijkstra(good).status == SearchStatus::InvalidCost, "bad weight");
        small.edge(edge) = 6;
        verify();
        expect(solver.dijkstra(Problem(small, b, a)).status == SearchStatus::NoPath, "no path");
        verify();
        expect(solver.dijkstra(large).cost == 1, "return to larger graph");
        return first;
    }();
    expect(saved.cost == 1 && saved.path == std::vector{direct}, "result survives solver destruction");
}

void test_nested_calls_and_exceptions() {
    Graph graph;
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    const auto ab = graph.add_edge(a, b, 1);
    const auto bc = graph.add_edge(b, c, 2);
    const Problem outer(graph, a, c);
    const Problem inner(graph, b, c);
    SearchSolver<EdgeId, int> first;
    SearchSolver<EdgeId, int> second;
    const auto baseline = dijkstra(outer);
    const auto nested = dijkstra(inner);
    const auto outside = first.a_star(outer, [&](StateIndex) {
        const auto inside = second.dijkstra(inner);
        expect(inside.path == nested.path && inside.cost == nested.cost, "nested query");
        return 0;
    });
    expect(outside.cost == baseline.cost && outside.path == baseline.path, "outer query");
    expect_throws<std::out_of_range>([&] {
        first.dijkstra(GraphSearch(graph, a, c, [](int price) {
            if (price == 2) throw std::out_of_range("user price");
            return price;
        }));
    }, "exceptions in edge projection escape");
    expect_throws<std::bad_alloc>([&] {
        first.a_star(outer, [](StateIndex index) {
            if (index == 1) throw std::bad_alloc{};
            return 0;
        });
    }, "allocation error is not no path");
    expect(first.dijkstra(outer).path == std::vector{ab, bc}, "solver after exceptions");
}

} // namespace

int main() {
    return graph_tests::run([] {
        test_heuristic_selection();
        test_reopening();
        test_implicit_task();
        test_borrowed_cursor();
        test_invalid_indices();
        test_reuse_and_lifetime();
        test_nested_calls_and_exceptions();
    });
}
