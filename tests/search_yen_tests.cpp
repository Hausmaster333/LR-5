#include "graph_test_support.hpp"

#include <graph/graph.hpp>
#include <search/search.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace {

using graph::EdgeId;
using graph::VertexId;
using graph_tests::expect;
using graph_tests::expect_throws;
using search::YenStatus;
using search::yen;

struct Link {
    int price;
};

template <class G>
void test_parallel_and_replan() {
    G graph;
    const auto start = graph.add_vertex();
    const auto unused = graph.add_vertex();
    const auto junction = graph.add_vertex();
    const auto goal = graph.add_vertex();
    graph.add_edge(start, start, Link{0});
    const auto expensive = graph.add_edge(start, goal, Link{50});
    const auto cheap = graph.add_edge(start, goal, Link{10});
    const auto through_a = graph.add_edge(start, junction, Link{8});
    const auto through_b = graph.add_edge(junction, goal, Link{12});
    graph.remove_vertex(unused);
    expect(graph.index_of(goal) != goal.value, "test covers relocated dense indices");

    const auto costs = &Link::price;
    const auto open = yen(graph, start, goal, 3, costs);
    expect(open.status == YenStatus::Complete && open.routes.size() == 3, "three alternatives");
    expect(open.routes[0].cost == 10 && open.routes[0].path == std::vector{cheap}, "cheaper parallel edge");
    expect(open.routes[1].cost == 20 && open.routes[1].path == std::vector{through_a, through_b}, "detour second");
    expect(open.routes[2].cost == 50 && open.routes[2].path == std::vector{expensive}, "expensive edge kept");

    const auto edge_count = graph.edge_count();
    const auto replanned = yen(graph, start, goal, 3, costs, [=](EdgeId edge) { return edge != cheap; });
    expect(replanned.status == YenStatus::Exhausted && replanned.routes.size() == 2, "fewer alternatives after closure");
    expect(replanned.routes[0].cost == 20 && replanned.routes[0].path == open.routes[1].path,
        "closure replans to the detour");
    expect(replanned.routes[1].path == std::vector{expensive} && graph.edge_count() == edge_count
        && graph.contains_edge(cheap), "filter neither counts the closure as error nor edits the graph");
    expect(open.routes.front().path == std::vector{cheap}, "previous result is retained independently");

    const auto reverse = yen(graph, goal, start, 3, costs);
    if constexpr (graph::Undirected<G>) {
        expect(reverse.status == YenStatus::Complete && reverse.routes.front().path == std::vector{cheap}
            && reverse.routes[1].path == std::vector{through_b, through_a}, "reverse undirected edge sequences");
    } else {
        expect(reverse.status == YenStatus::Exhausted && reverse.routes.empty(), "no reverse directed route");
    }
}

void test_equal_prices_and_prefix_block() {
    graph::DirectedGraph<int> graph;
    const auto start = graph.add_vertex();
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    const auto goal = graph.add_vertex();

    const auto sa = graph.add_edge(start, a, 1);
    const auto ag = graph.add_edge(a, goal, 1);
    const auto sb = graph.add_edge(start, b, 1);
    const auto bg = graph.add_edge(b, goal, 2);
    const auto ac = graph.add_edge(a, c, 1);
    const auto cg = graph.add_edge(c, goal, 1);
    graph.add_edge(c, a, 0);
    graph.add_edge(c, start, 0);
    graph.add_edge(a, a, 0);

    const auto result = yen(graph, start, goal, 4);
    expect(result.status == YenStatus::Exhausted && result.routes.size() == 3, "prefix vertices cannot reappear");
    expect(result.routes[0].path == std::vector{sa, ag}, "minimum cost first");
    expect(result.routes[1].cost == 3 && result.routes[1].path == std::vector{sb, bg},
        "equal candidates are popped in the order they were generated");
    expect(result.routes[2].cost == 3 && result.routes[2].path == std::vector{sa, ac, cg},
        "old candidate survives the generation of new spur searches");
    expect(result.metrics.peak_candidates >= 2 && result.metrics.searches > result.routes.size(),
        "candidate and search metrics cover actual work");

    const auto interrupted = yen(graph, start, goal, 4, search::SearchLimits{6});
    expect(interrupted.status == YenStatus::BudgetExceeded && interrupted.metrics.peak_candidates == 1
        && interrupted.routes.size() == 1 && interrupted.routes[0].path == std::vector{sa, ag},
        "a queued spur is not accepted before all potential cheaper spurs are searched");
}

void test_limits_and_errors() {
    graph::DirectedGraph<int> graph;
    const auto start = graph.add_vertex();
    const auto mid = graph.add_vertex();
    const auto goal = graph.add_vertex();
    const auto first = graph.add_edge(start, goal, 1);
    graph.add_edge(start, mid, 2);
    const auto suffix = graph.add_edge(mid, goal, 3);

    const auto zero = yen(graph, start, goal, 0);
    expect(zero.status == YenStatus::Complete && zero.routes.empty() && zero.metrics.searches == 0, "valid k=0");
    const auto self = yen(graph, goal, goal, 2, search::SearchLimits{0});
    expect(self.status == YenStatus::Exhausted && self.routes.size() == 1
        && self.routes[0].path.empty() && self.routes[0].cost == 0 && self.metrics.expanded == 0,
        "the empty self route is unique");
    const VertexId invalid{9999};
    const auto bad_start = yen(graph, invalid, goal, 0);
    const auto bad_goal = yen(graph, start, invalid, 3);
    expect(bad_start.status == YenStatus::InvalidQuery && bad_goal.status == YenStatus::InvalidQuery
        && bad_start.metrics.searches == 0 && bad_goal.metrics.searches == 0, "IDs are checked before the search");

    const auto interrupted = yen(graph, start, goal, 2, search::SearchLimits{1});
    expect(interrupted.status == YenStatus::BudgetExceeded && interrupted.routes.size() == 1
        && interrupted.routes[0].path == std::vector{first} && interrupted.metrics.expanded == 1,
        "the whole request has a single budget and keeps its established prefix");
    const auto no_budget = yen(graph, start, goal, 2, search::SearchLimits{0});
    expect(no_budget.status == YenStatus::BudgetExceeded && no_budget.routes.empty(), "cannot find first route");
    expect(yen(graph, start, goal, 1, search::SearchLimits{1}).status == YenStatus::Complete, "exact budget for one route");

    graph.edge(suffix) = -1;
    const auto invalid_later = yen(graph, start, goal, 2);
    expect(invalid_later.status == YenStatus::InvalidCost && invalid_later.routes.empty()
        && invalid_later.metrics.searches >= 2, "bad later weight invalidates the query, not normal exhaustion");
    const auto filtered = yen(graph, start, goal, 2, [](int price) { return price; },
        [suffix](EdgeId edge) { return edge != suffix; });
    expect(filtered.status == YenStatus::Exhausted && filtered.routes.size() == 1,
        "a filtered edge's weight is never consulted");
    expect_throws<std::out_of_range>([&] {
        (void)yen(graph, start, goal, 2, [](int) -> int { throw std::out_of_range("user price"); });
    }, "a user callback exception is not confused with invalid endpoints");
}

void test_cost_range() {
    graph::DirectedGraph<std::uint8_t> graph;
    const auto start = graph.add_vertex();
    const auto mid = graph.add_vertex();
    const auto spur = graph.add_vertex();
    const auto goal = graph.add_vertex();
    const auto prefix = graph.add_edge(start, mid, 250);
    const auto max_cost = graph.add_edge(mid, goal, 5);
    graph.add_edge(mid, spur, 4);
    const auto last = graph.add_edge(spur, goal, 2);
    const auto limited = yen(graph, start, goal, 2);
    expect(limited.status == YenStatus::CostLimitReached && limited.routes.size() == 1
        && limited.routes[0].cost == 255 && limited.routes[0].path == std::vector{prefix, max_cost},
        "last representable price is valid and an overflowing spur is not reported as exhausted");
    expect(yen(graph, start, goal, 1).status == YenStatus::Complete, "an unnecessary spur is not searched");

    const auto other = graph.add_edge(start, goal, 255);
    const auto complete = yen(graph, start, goal, 2);
    expect(complete.status == YenStatus::Complete && complete.routes.size() == 2, "overflow does not hide a valid alternative");
    expect(complete.routes[0].path == std::vector{other} && complete.routes[1].path == std::vector{prefix, max_cost},
        "the full representable alternatives are ordered deterministically");
    expect(yen(graph, start, goal, 3).status == YenStatus::CostLimitReached, "an exhausted representable set is incomplete");

    graph.edge(last) = 0;
    const auto recovered = yen(graph, start, goal, 4);
    expect(recovered.status == YenStatus::Exhausted && recovered.routes.size() == 3 && recovered.routes[0].cost == 254,
        "reduced price restores the missing route");
}

template <class Cost>
void test_floating_prefix() {
    graph::DirectedGraph<Cost> graph;
    const auto start = graph.add_vertex();
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    const auto short_spur = graph.add_vertex();
    const auto goal = graph.add_vertex();
    const auto large = std::ldexp(Cost{1}, std::numeric_limits<Cost>::digits);
    const auto first = graph.add_edge(start, a, large);
    const auto direct = graph.add_edge(a, goal, Cost{});
    const auto long_a = graph.add_edge(a, b, Cost{1});
    const auto long_b = graph.add_edge(b, c, Cost{1});
    const auto long_c = graph.add_edge(c, goal, Cost{1});
    const auto short_a = graph.add_edge(a, short_spur, Cost{2});
    const auto short_b = graph.add_edge(short_spur, goal, Cost{});

    const auto result = yen(graph, start, goal, 3);
    expect(result.status == YenStatus::Complete && result.routes[0].path == std::vector{first, direct},
        "first path matches Dijkstra with the same weights");
    expect(result.routes[1].path == std::vector{first, long_a, long_b, long_c}
        && result.routes[1].cost == large, "spur uses the prefix in each floating-point addition");
    expect(result.routes[2].path == std::vector{first, short_a, short_b}
        && result.routes[2].cost == large + Cost{2}, "independently adding prefix and suffix would misorder these paths");

    graph.edge(direct) = std::numeric_limits<Cost>::infinity();
    const auto invalid = yen(graph, start, goal, 1);
    expect(invalid.status == YenStatus::InvalidCost && invalid.routes.empty(), "nonfinite cost is detected");
}

struct InputEdge {
    std::size_t from;
    std::size_t to;
    EdgeId id;
    int weight;
    bool available;
};

template <class G>
void test_against_reference(std::uint32_t seed) {
    std::mt19937 random(seed);
    for (std::size_t sample = 0; sample < 40; ++sample) {
        G graph;
        const auto temporary = graph.add_vertex();
        const std::size_t count = 2 + random() % 5;
        std::vector<VertexId> vertices;
        std::vector<InputEdge> edges;
        for (std::size_t i = 0; i < count; ++i) vertices.push_back(graph.add_vertex());

        const auto edge_count = random() % 16;
        for (std::size_t i = 0; i < edge_count; ++i) {
            const auto from = random() % count;
            const auto to = random() % count;
            const auto cost = static_cast<int>(random() % 6);
            const auto id = graph.add_edge(vertices[from], vertices[to], cost);
            edges.push_back({from, to, id, cost, random() % 5 != 0});
        }
        graph.remove_vertex(temporary);

        for (std::size_t from = 0; from < count; ++from) {
            for (std::size_t to = 0; to < count; ++to) {
                std::vector<search::YenRoute<int>> expected;
                std::vector<bool> visited(count);
                std::vector<EdgeId> path;
                // Полный перебор по входному списку рёбер, не по интерфейсу Graph.
                const auto enumerate = [&](auto&& recurse, std::size_t current, int cost) -> void {
                    if (current == to) {
                        expected.push_back({path, cost});
                        return;
                    }
                    visited[current] = true;
                    for (const auto& edge : edges) {
                        if (!edge.available) continue;
                        std::size_t next;
                        if (edge.from == current) {
                            next = edge.to;
                        } else if (graph::Undirected<G> && edge.to == current) {
                            next = edge.from;
                        } else {
                            continue;
                        }
                        if (visited[next]) continue;
                        path.push_back(edge.id);
                        recurse(recurse, next, cost + edge.weight);
                        path.pop_back();
                    }
                    visited[current] = false;
                };
                enumerate(enumerate, from, 0);
                std::sort(expected.begin(), expected.end(),
                    [](const auto& left, const auto& right) { return left.cost < right.cost; });
                const auto available = [&](EdgeId id) {
                    const auto edge = std::find_if(edges.begin(), edges.end(),
                        [id](const InputEdge& input) { return input.id == id; });
                    return edge != edges.end() && edge->available;
                };
                const auto k = 1 + random() % 8;
                const auto compare = [&](std::size_t limit) {
                    const auto result = yen(graph, vertices[from], vertices[to], limit,
                        [](int weight) { return weight; }, available);
                    const auto size = std::min(limit, expected.size());
                    expect(result.status == (size == limit ? YenStatus::Complete : YenStatus::Exhausted)
                        && result.routes.size() == size, "count and outcome match exhaustive enumeration");
                    for (std::size_t i = 0; i < size; ++i) {
                        const auto& route = result.routes[i];
                        expect(route.cost == expected[i].cost, "k smallest prices including ties");
                        expect(std::any_of(expected.begin(), expected.end(), [&](const auto& input) {
                            return route.path == input.path && route.cost == input.cost;
                        }), "every route is a valid directed or undirected simple edge sequence");
                        for (std::size_t j = 0; j < i; ++j) {
                            expect(result.routes[j].path != route.path, "equal prices do not collapse or duplicate routes");
                        }
                    }
                    return result;
                };
                const auto actual = compare(k);
                if (sample % 5 == 0) {
                    const auto repeated = compare(k);
                    for (std::size_t i = 0; i < actual.routes.size(); ++i) {
                        expect(actual.routes[i].path == repeated.routes[i].path, "repeated query has deterministic ties");
                    }
                    (void)compare(expected.size() + 1);
                }
            }
        }
    }
}

} // namespace

int main() {
    return graph_tests::run([] {
        test_parallel_and_replan<graph::DirectedGraph<Link>>();
        test_parallel_and_replan<graph::UndirectedGraph<Link>>();
        test_equal_prices_and_prefix_block();
        test_limits_and_errors();
        test_cost_range();
        test_floating_prefix<float>();
        test_floating_prefix<double>();
        test_against_reference<graph::DirectedGraph<int>>(49017);
        test_against_reference<graph::UndirectedGraph<int>>(41049);
    });
}
