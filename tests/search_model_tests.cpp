#include "graph_test_support.hpp"

#include <graph/graph.hpp>
#include <search/search.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

namespace {

using graph::EdgeId;
using graph::VertexId;
using graph_tests::expect;
using search::SearchResult;
using search::SearchSolver;
using search::SearchStatus;
using search::StateIndex;

constexpr auto unreachable = std::numeric_limits<int>::max() / 4;
using Matrix = std::vector<std::vector<int>>;

// Эталон строится из входных рёбер, независимо от обходов графа и очереди.
void floyd_warshall(Matrix& distances) {
    for (std::size_t via = 0; via < distances.size(); ++via) {
        for (auto& row : distances) {
            for (std::size_t to = 0; to < row.size(); ++to) {
                row[to] = std::min(row[to], row[via] + distances[via][to]);
            }
        }
    }
}

template <graph::Graph G>
struct WithEstimate : search::GraphSearch<G> {
    const std::vector<int>& estimates;

    int heuristic(StateIndex index) const { return estimates.at(index); }
};

template <graph::Graph G>
void check_result(const G& graph, VertexId start, VertexId finish,
    int expected, const SearchResult<EdgeId, int>& result) {
    if (expected == unreachable) {
        expect(result.status == SearchStatus::NoPath && result.path.empty() && result.cost == 0,
            "unreachable pair");
        return;
    }
    expect(result.is_found() && result.cost == expected, "Floyd-Warshall distance");
    expect(result.path.size() < graph.vertex_count(), "simple path without zero cycles");
    auto current = start;
    int total = 0;
    for (const auto edge : result.path) {
        expect(graph.contains_edge(edge), "live edge");
        const auto ends = graph.endpoints(edge);
        if (ends.from == current) {
            current = ends.to;
        } else {
            expect(!G::is_directed && ends.to == current, "contiguous path with legal direction");
            current = ends.from;
        }
        total += graph.edge(edge);
    }
    expect(current == finish && total == expected, "destination and sum of concrete edges");
}

template <graph::Graph G>
void compare_random_graphs(std::uint32_t seed) {
    std::mt19937 random(seed);
    SearchSolver<EdgeId, int> solver;
    for (int sample = 0; sample < 80; ++sample) {
        G graph;
        const std::size_t count = 2 + random() % 10;
        std::vector<VertexId> ids;
        const auto spare = graph.add_vertex();
        Matrix distances(count, std::vector<int>(count, unreachable));
        for (std::size_t i = 0; i < count; ++i) {
            ids.push_back(graph.add_vertex());
            distances[i][i] = 0;
        }
        const auto edges = random() % (2 * count * count);
        for (std::size_t i = 0; i < edges; ++i) {
            const auto from = random() % count;
            const auto to = random() % count;
            const int cost = static_cast<int>(random() % 13);
            graph.add_edge(ids[from], ids[to], cost);
            distances[from][to] = std::min(distances[from][to], cost);
            if constexpr (!G::is_directed) distances[to][from] = distances[from][to];
        }
        graph.remove_vertex(spare);
        floyd_warshall(distances);
        for (std::size_t to = 0; to < count; ++to) {
            std::vector<int> estimates(count);
            for (std::size_t i = 0; i < count; ++i) {
                const auto cost = distances[i][to];
                // Зануление части точных оценок сохраняет допустимость, но не согласованность.
                estimates[graph.index_of(ids[i])] = cost == unreachable || random() % 2 == 0 ? 0 : cost;
            }
            for (std::size_t from = 0; from < count; ++from) {
                const auto a = ids[from];
                const auto b = ids[to];
                const WithEstimate<G> task{{graph, a, b}, estimates};
                const auto h = [&](StateIndex index) { return estimates.at(index) / 2; };
                const auto check = [&](const auto& result) {
                    check_result(graph, a, b, distances[from][to], result);
                };
                check(solver.dijkstra(task));
                check(solver.a_star(task));
                check(solver.a_star(task, h));
                check(search::dijkstra(graph, a, b));
                check(search::a_star(task));
                check(search::a_star(task, h));
            }
        }
    }
}

} // namespace

int main() {
    return graph_tests::run([] {
        compare_random_graphs<graph::DirectedGraph<int>>(1729);
        compare_random_graphs<graph::UndirectedGraph<int>>(8675309);
    });
}
