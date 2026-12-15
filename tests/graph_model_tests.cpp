#include "graph_test_support.hpp"

#include <graph/graph.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <random>
#include <utility>
#include <vector>

namespace {

using graph::EdgeId;
using graph::Endpoints;
using graph::VertexId;
using graph::VertexIndex;
using graph_tests::expect;

struct ModelEdge {
    Endpoints endpoints;
    int data;
};

struct Model {
    std::vector<std::optional<int>> vertices;
    std::vector<std::optional<ModelEdge>> edges;
    std::vector<VertexId> dense_vertices;
    std::vector<EdgeId> live_edges;

    void remove_vertex(std::size_t position) {
        const auto id = dense_vertices[position];
        vertices[id.value].reset();
        dense_vertices[position] = dense_vertices.back();
        dense_vertices.pop_back();
        std::erase_if(live_edges, [&](EdgeId edge_id) {
            const auto ends = edges[edge_id.value]->endpoints;
            if (ends.from == id || ends.to == id) {
                edges[edge_id.value].reset();
                return true;
            }
            return false;
        });
    }

    void remove_edge(std::size_t position) {
        edges[live_edges[position].value].reset();
        live_edges[position] = live_edges.back();
        live_edges.pop_back();
    }

    void clear() {
        for (const auto id : dense_vertices) {
            vertices[id.value].reset();
        }
        for (const auto id : live_edges) {
            edges[id.value].reset();
        }
        dense_vertices.clear();
        live_edges.clear();
    }
};

using Step = std::pair<std::uint32_t, std::uint32_t>;

template <graph::Graph G>
void verify(const G& graph, const Model& model) {
    expect(graph.vertex_count() == model.dense_vertices.size(), "vertex counts agree with the model");
    expect(graph.edge_count() == model.live_edges.size(), "edge counts agree with the model");

    auto vertices = graph.vertices();
    for (VertexIndex index = 0; index < model.dense_vertices.size(); ++index) {
        const auto id = model.dense_vertices[index];
        expect(graph.id_at(index) == id && graph.index_of(id) == index && graph.vertex(id) == model.vertices[id.value],
            "dense vertex positions, IDs and data agree with the model");
        expect(vertices.next() == id, "vertex traversal follows the dense array");
    }
    expect(!vertices.next() && !vertices.next(), "vertex traversal is exhausted");
    for (std::size_t position = 0; position < model.vertices.size(); ++position) {
        const VertexId id{static_cast<std::uint32_t>(position)};
        expect(graph.contains_vertex(id) == model.vertices[position].has_value(), "vertex tombstones agree");
    }

    std::vector<bool> seen(model.edges.size());
    auto edges = graph.edges();
    while (const auto edge = edges.next()) {
        const auto id = edge->id;
        expect(id.value < model.edges.size() && model.edges[id.value] && !seen[id.value],
            "edge traversal returns each surviving ID once");
        const auto& expected = *model.edges[id.value];
        const Endpoints ends{edge->from, edge->to};
        expect(ends == expected.endpoints && graph.endpoints(id) == ends, "edge endpoints agree with the model");
        expect(edge->data == expected.data && &edge->data == &graph.edge(id), "edge traversal uses stored data");
        seen[id.value] = true;
    }
    expect(!edges.next(), "edge traversal stays exhausted");
    for (std::size_t position = 0; position < model.edges.size(); ++position) {
        const EdgeId id{static_cast<std::uint32_t>(position)};
        const auto live = model.edges[position].has_value();
        expect(graph.contains_edge(id) == live && seen[position] == live, "edge presence and tombstones agree");
    }

    std::vector<std::vector<Step>> expected_steps(model.vertices.size());
    std::vector<std::size_t> incoming(model.vertices.size());
    for (const auto id : model.live_edges) {
        const auto [from, to] = model.edges[id.value]->endpoints;
        expected_steps[from.value].emplace_back(id.value, to.value);
        if constexpr (graph::Directed<G>) {
            ++incoming[to.value];
        } else if (from != to) {
            expected_steps[to.value].emplace_back(id.value, from.value);
        }
    }

    for (const auto id : model.dense_vertices) {
        auto by_id = graph.neighbors(id);
        auto by_index = graph.neighbors_at(graph.index_of(id));
        std::vector<Step> observed;
        while (const auto step = by_id.next()) {
            const auto indexed = by_index.next();
            expect(indexed && indexed->id == step->id && graph.id_at(indexed->to) == step->to,
                "indexed and public neighbors describe the same transition");
            expect(&indexed->data == &step->data && &step->data == &graph.edge(step->id),
                "both traversals use the stored edge data");
            observed.emplace_back(step->id.value, step->to.value);
        }
        expect(!by_id.next() && !by_index.next() && !by_index.next(), "neighbor traversals are both exhausted");
        auto& expected = expected_steps[id.value];
        std::sort(expected.begin(), expected.end());
        std::sort(observed.begin(), observed.end());
        expect(observed == expected, "complete adjacency agrees with the model");
        if constexpr (graph::Directed<G>) {
            expect(graph.in_degree(id) == incoming[id.value] && graph.out_degree(id) == expected.size(),
                "directed degrees agree with the model");
        } else {
            const auto loops = std::count_if(expected.begin(), expected.end(),
                [id](Step step) { return step.second == id.value; });
            expect(graph.degree(id) == expected.size() + static_cast<std::size_t>(loops),
                "undirected degree includes two per loop");
        }
    }
}

template <graph::Graph G>
void run_model(std::uint32_t seed) {
    std::mt19937 random(seed);
    G graph;
    Model model;
    for (int step = 0; step < 3000; ++step) {
        const auto action = random() % 100;
        const auto data = static_cast<int>(random() % 4000) - 2000;
        const auto size = model.dense_vertices.size();
        if (size == 0 || (action < 24 && size < 60)) {
            const auto vertex = graph.add_vertex(data);
            expect(vertex.value == model.vertices.size(), "new vertex ID advances monotonically");
            model.vertices.emplace_back(data);
            model.dense_vertices.push_back(vertex);
        } else if (action < 36) {
            const auto position = random() % size;
            graph.remove_vertex(model.dense_vertices[position]);
            model.remove_vertex(position);
        } else if (action < 75) {
            const auto from = model.dense_vertices[random() % size];
            const auto to = (random() % 4 == 0) ? from : model.dense_vertices[random() % size];
            const auto edge = graph.add_edge(from, to, data);
            expect(edge.value == model.edges.size(), "new edge ID advances monotonically");
            model.edges.emplace_back(ModelEdge{{from, to}, data});
            model.live_edges.push_back(edge);
        } else if (action < 89 && !model.live_edges.empty()) {
            const auto position = random() % model.live_edges.size();
            graph.remove_edge(model.live_edges[position]);
            model.remove_edge(position);
        } else if (action < 99) {
            const auto vertex = model.dense_vertices[random() % size];
            graph.vertex(vertex) = data;
            model.vertices[vertex.value] = data;
            if (!model.live_edges.empty()) {
                const auto edge = model.live_edges[random() % model.live_edges.size()];
                graph.edge(edge) = data;
                model.edges[edge.value]->data = data;
            }
        } else {
            graph.clear();
            model.clear();
        }
        verify(graph, model);
    }
}

} // namespace

int main() {
    return graph_tests::run([] {
        for (const std::uint32_t seed : {11u, 42u, 429u, 9001u}) {
            run_model<graph::DirectedGraph<int, int>>(seed);
            run_model<graph::UndirectedGraph<int, int>>(seed);
        }
    });
}
