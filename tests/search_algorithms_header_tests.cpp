#include <search/algorithms.hpp>

#include "graph_test_support.hpp"

#include <graph/graph.hpp>

#include <vector>

int main() {
    return graph_tests::run([] {
        graph::DirectedGraph<int> graph;
        const auto start = graph.add_vertex();
        const auto goal = graph.add_vertex();
        const auto cheaper = graph.add_edge(start, goal, 2);
        const auto alternative = graph.add_edge(start, goal, 5);

        const search::YenResult<int> result = search::yen(graph, start, goal, 2);
        graph_tests::expect(result.status == search::YenStatus::Complete && result.routes.size() == 2,
            "algorithms.hpp exposes Yen and its result");
        graph_tests::expect(result.routes[0].cost == 2 && result.routes[0].path == std::vector{cheaper}
            && result.routes[1].cost == 5 && result.routes[1].path == std::vector{alternative},
            "direct include returns both concrete routes in price order");
    });
}
