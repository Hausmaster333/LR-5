#include "graph_test_support.hpp"

#include <graph/graph.hpp>
#include <search/graph_traversal.hpp>
#include <search/search.hpp>

#include <algorithm>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using graph::EdgeId;
using graph::VertexId;
using graph::VertexIndex;
using graph_tests::expect;
using graph_tests::expect_throws;
using search::bfs;
using search::dfs;

using Directed = graph::DirectedGraph<int>;
using Undirected = graph::UndirectedGraph<int>;

static_assert(std::same_as<decltype(bfs(std::declval<const Directed&>(), VertexId{}, VertexId{})),
    std::optional<std::vector<EdgeId>>>);
static_assert(std::same_as<decltype(dfs(std::declval<const Undirected&>(), VertexId{})), std::vector<VertexId>>);

template <class G>
void test_paths_and_order() {
    G graph;
    const auto start = graph.add_vertex();
    const auto removed = graph.add_vertex();
    const auto right = graph.add_vertex();
    const auto left = graph.add_vertex();
    const auto branch = graph.add_vertex();
    const auto detour = graph.add_vertex();
    const auto isolated = graph.add_vertex();
    const auto goal = graph.add_vertex();

    graph.add_edge(start, start, 0);
    const auto left_first = graph.add_edge(start, left, 100);
    const auto left_second = graph.add_edge(start, left, -100);
    const auto right_first = graph.add_edge(start, right, 2);
    graph.add_edge(left, right, 0);
    graph.add_edge(right, branch, 0);
    const auto left_goal = graph.add_edge(left, goal, 100);
    const auto right_goal = graph.add_edge(right, goal, 1);
    graph.add_edge(left, detour, 0);
    graph.add_edge(detour, left, 0);

    const G& source = graph;
    const auto reflexive = bfs(source, isolated, isolated);
    expect(reflexive && reflexive->empty(), "a valid zero-edge path is not a failed query");
    expect(!bfs(source, start, isolated), "unreachable target gives nullopt");
    expect(dfs(source, isolated) == std::vector{isolated}, "isolated start is visited once");
    const auto chosen = bfs(source, start, goal);
    expect(chosen && *chosen == std::vector{left_first, left_goal},
        "first path in adjacency order with the fewest hops, ignoring weights and dense-index order");
    expect(left_second != left_first, "parallel edges really are different");
    expect(dfs(source, start) == std::vector{start, left, right, branch, goal, detour},
        "DFS enters only as it descends, as recursive DFS would with these neighbors");

    const auto reversed = bfs(source, goal, start);
    if constexpr (graph::Directed<G>) {
        expect(!reversed && dfs(source, goal) == std::vector{goal}, "directed edges are not reversed");
    } else {
        expect(reversed && *reversed == std::vector{left_goal, left_first}, "reverse undirected path keeps edge IDs");
    }

    graph.remove_vertex(removed);
    expect(graph.index_of(goal) != goal.value, "the target moved to a different dense index");
    expect(bfs(source, start, goal) == chosen, "path uses current indices but returns stable edge IDs");
    expect(dfs(source, start) == std::vector{start, left, right, branch, goal, detour},
        "unrelated vertex relocation does not change adjacency order");

    graph.remove_edge(left_first);
    const auto reordered = bfs(source, start, goal);
    expect(reordered && *reordered == std::vector{right_first, right_goal},
        "tie winner changes when removing an edge swaps the adjacency order");
    expect(chosen && chosen->front() == left_first, "saved result owns its IDs after edge removal");

    expect_throws<std::out_of_range>([&] { (void)bfs(source, removed, goal); }, "deleted start is invalid");
    expect_throws<std::out_of_range>([&] { (void)bfs(source, start, removed); }, "deleted goal is invalid");
    expect_throws<std::out_of_range>([&] { (void)bfs(source, removed, removed); }, "unknown equal endpoints are invalid");
    expect_throws<std::out_of_range>([&] { (void)dfs(source, removed); }, "DFS rejects deleted start");

    G empty;
    constexpr VertexId unknown{std::numeric_limits<std::uint32_t>::max()};
    expect_throws<std::out_of_range>([&] { (void)bfs(empty, unknown, unknown); }, "BFS validates empty graph");
    expect_throws<std::out_of_range>([&] { (void)dfs(empty, unknown); }, "DFS validates empty graph");
}

struct ProbeGraph : Directed {
    mutable std::size_t cursors_opened = 0;
    mutable std::size_t cursor_calls = 0;

    struct Cursor {
        const ProbeGraph& source;
        Directed::IndexedNeighbors inner;

        Cursor(const ProbeGraph& graph, VertexIndex index)
            : source(graph), inner(graph.Directed::neighbors_at(index)) {}
        Cursor(const Cursor&) = delete;
        Cursor(Cursor&&) = delete;

        auto next() && {
            ++source.cursor_calls;
            return inner.next();
        }
    };

    Cursor neighbors_at(VertexIndex index) const {
        ++cursors_opened;
        return Cursor(*this, index);
    }
};

static_assert(graph::Graph<ProbeGraph> && !std::move_constructible<ProbeGraph::Cursor>);

void test_lazy_neighbors() {
    ProbeGraph graph;
    const auto start = graph.add_vertex();
    const auto other = graph.add_vertex();
    const auto goal = graph.add_vertex();
    const auto last = graph.add_vertex();
    graph.add_edge(start, other, 1);
    const auto edge = graph.add_edge(start, goal, 1);
    graph.add_edge(start, last, 1);

    const auto self = bfs(graph, start, start);
    expect(self && self->empty() && graph.cursors_opened == 0, "zero-edge result does not open a cursor");
    const auto path = bfs(graph, start, goal);
    expect(path && *path == std::vector{edge}, "BFS handles nonmovable cursors");
    expect(graph.cursors_opened == 1 && graph.cursor_calls == 2, "BFS stops at discovery, without scanning later edges");

    graph.cursors_opened = 0;
    graph.cursor_calls = 0;
    expect(dfs(graph, start) == std::vector{start, other, goal, last}, "DFS handles nonmovable cursors");
    expect(graph.cursors_opened == 4 && graph.cursor_calls == 7, "each DFS cursor and edge is consumed just once");
}

template <class G>
void test_deep_graph() {
    constexpr std::size_t count = 65536;
    G graph;
    std::vector<VertexId> vertices;
    std::vector<EdgeId> edges;
    vertices.reserve(count);
    edges.reserve(count - 1);
    for (std::size_t i = 0; i < count; ++i) {
        vertices.push_back(graph.add_vertex());
        if (i != 0) edges.push_back(graph.add_edge(vertices[i - 1], vertices[i]));
    }
    expect(dfs(graph, vertices.front()) == vertices, "large depth does not use recursion");
    const auto path = bfs(graph, vertices.front(), vertices.back());
    expect(path && *path == edges, "reconstruct a long path iteratively");
}

struct InputEdge {
    std::size_t from;
    std::size_t to;
    EdgeId id;
};

template <class G>
void test_against_reference(std::uint32_t seed) {
    std::mt19937 random(seed);
    for (std::size_t sample = 0; sample < 80; ++sample) {
        G graph;
        const auto temporary = graph.add_vertex();
        const std::size_t count = 2 + random() % 8;
        std::vector<VertexId> vertices;
        std::vector<InputEdge> edges;
        std::vector<std::vector<std::size_t>> adjacency(count);
        std::vector distances(count, std::vector(count, count));
        for (std::size_t i = 0; i < count; ++i) {
            vertices.push_back(graph.add_vertex());
            distances[i][i] = 0;
        }

        const auto edge_count = random() % (2 * count * count);
        for (std::size_t i = 0; i < edge_count; ++i) {
            const auto from = random() % count;
            const auto to = random() % count;
            const auto id = graph.add_edge(vertices[from], vertices[to], static_cast<int>(random() % 21) - 10);
            edges.push_back({from, to, id});
            adjacency[from].push_back(to);
            if (from != to) distances[from][to] = 1;
            if constexpr (graph::Undirected<G>) {
                if (from != to) {
                    adjacency[to].push_back(from);
                    distances[to][from] = 1;
                }
            }
        }
        graph.remove_vertex(temporary);

        // Независимое число шагов из исходных рёбер, без очереди и обходов Graph.
        for (std::size_t via = 0; via < count; ++via) {
            for (auto& row : distances) {
                for (std::size_t to = 0; to < count; ++to) {
                    row[to] = std::min(row[to], row[via] + distances[via][to]);
                }
            }
        }

        for (std::size_t from = 0; from < count; ++from) {
            std::vector<bool> visited(count);
            std::vector<VertexId> expected_order;
            // Рекурсивный эталон допускается только на маленьком входе теста.
            const auto visit = [&](auto&& recurse, std::size_t index) -> void {
                visited[index] = true;
                expected_order.push_back(vertices[index]);
                for (const auto next : adjacency[index]) {
                    if (!visited[next]) recurse(recurse, next);
                }
            };
            visit(visit, from);
            expect(dfs(graph, vertices[from]) == expected_order, "DFS matches recursive reference");

            for (std::size_t to = 0; to < count; ++to) {
                const auto path = bfs(graph, vertices[from], vertices[to]);
                const auto distance = distances[from][to];
                if (distance == count) {
                    expect(!path, "unreachable according to Floyd-Warshall");
                    continue;
                }
                expect(path && path->size() == distance, "minimum number of edges according to Floyd-Warshall");
                auto current = from;
                for (const auto edge : *path) {
                    const auto input = std::find_if(edges.begin(), edges.end(),
                        [edge](const InputEdge& entry) { return entry.id == edge; });
                    expect(input != edges.end(), "path uses a real input EdgeId");
                    if (input->from == current) {
                        current = input->to;
                    } else {
                        expect(graph::Undirected<G> && input->to == current, "path edges join in legal directions");
                        current = input->from;
                    }
                }
                expect(current == to, "path reaches the requested target");
            }
        }
    }
}

} // namespace

int main() {
    return graph_tests::run([] {
        test_paths_and_order<Directed>();
        test_paths_and_order<Undirected>();
        test_lazy_neighbors();
        test_deep_graph<Directed>();
        test_deep_graph<Undirected>();
        test_against_reference<Directed>(15401);
        test_against_reference<Undirected>(28109);
    });
}
