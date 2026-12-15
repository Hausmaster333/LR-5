#include "graph_test_support.hpp"

#include <graph/graph.hpp>

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace {

using graph::EdgeId;
using graph::Endpoints;
using graph::VertexId;
using graph::VertexIndex;
using graph_tests::expect;
using graph_tests::expect_throws;

using Directed = graph::DirectedGraph<int, int>;
using Undirected = graph::UndirectedGraph<int, int>;

template <class G, class Id>
concept CanRemoveVertex = requires (G& graph, Id id) { graph.remove_vertex(id); };

template <class G, class Id>
concept CanRemoveEdge = requires (G& graph, Id id) { graph.remove_edge(id); };

static_assert(std::same_as<decltype(VertexId::value), std::uint32_t>);
static_assert(std::same_as<decltype(EdgeId::value), std::uint32_t>);
static_assert(std::same_as<VertexIndex, std::uint32_t>);
static_assert(!std::same_as<VertexId, EdgeId>);
static_assert(!CanRemoveVertex<Directed, EdgeId> && !CanRemoveEdge<Directed, VertexId>);
static_assert(!CanRemoveVertex<Undirected, EdgeId> && !CanRemoveEdge<Undirected, VertexId>);
static_assert(graph::Graph<Directed> && graph::Directed<const Directed&> && !graph::Undirected<Directed>);
static_assert(graph::Graph<Undirected> && graph::Undirected<Undirected> && !graph::Directed<Undirected>);
static_assert(!graph::Graph<int> && !graph::Directed<int> && !graph::Undirected<int>);
static_assert(std::same_as<decltype(std::declval<Directed&>().vertex(VertexId{})), int&>);
static_assert(std::same_as<decltype(std::declval<Undirected&>().edge(EdgeId{})), int&>);
static_assert(std::same_as<decltype(std::declval<const Directed&>().edge(EdgeId{})), const int&>);
static_assert(std::same_as<decltype(std::declval<const Undirected&>().vertex(VertexId{})), const int&>);
static_assert(std::same_as<decltype(std::declval<Directed::IndexedNeighbors&>().next()->to), VertexIndex>);
static_assert(std::same_as<decltype(std::declval<Undirected::Neighbors&>().next()->to), VertexId>);
static_assert(std::same_as<decltype(std::declval<Undirected::Neighbors&>().next()->data), const int&>);
static_assert(!std::is_copy_constructible_v<Directed> && !std::is_move_constructible_v<Undirected>);

struct OwnedData {
    std::unique_ptr<int> value;

    explicit OwnedData(int initial) : value(std::make_unique<int>(initial)) {}
};

struct CopyFallback {
    static inline bool reject_copy = false;
    int value;

    explicit CopyFallback(int initial) : value(initial) {}
    CopyFallback(const CopyFallback& other) : value(other.value) {
        if (reject_copy) {
            throw std::runtime_error("graph data copy failed");
        }
    }

    CopyFallback(CopyFallback&&) {
        throw std::runtime_error("graph data move used for growth");
    }

    CopyFallback& operator=(CopyFallback&& other) noexcept {
        value = other.value;
        return *this;
    }
};

template <class G>
void test_empty_and_invalid() {
    G graph;
    const G& read = graph;
    auto vertices = read.vertices();
    auto edges = read.edges();
    expect(!vertices.next() && !vertices.next(), "empty vertex traversal stays exhausted");
    expect(!edges.next() && !edges.next(), "empty edge traversal stays exhausted");

    const auto a = graph.add_vertex(2);
    auto isolated = read.vertices();
    expect(isolated.next() == a && !isolated.next(), "traversal includes isolated vertices");
    auto neighbors = read.neighbors(a);
    auto indexed = read.neighbors_at(0);
    expect(!neighbors.next() && !neighbors.next(), "isolated ID traversal stays exhausted");
    expect(!indexed.next() && !indexed.next(), "isolated indexed traversal stays exhausted");

    constexpr VertexId unknown_vertex{500};
    constexpr EdgeId unknown_edge{500};
    expect(!graph.contains_vertex(unknown_vertex) && !graph.contains_edge(unknown_edge), "unknown IDs are absent");
    expect_throws<std::out_of_range>([&] { graph.vertex(unknown_vertex); }, "invalid mutable vertex lookup throws");
    expect_throws<std::out_of_range>([&] { read.vertex(unknown_vertex); }, "invalid const vertex lookup throws");
    expect_throws<std::out_of_range>([&] { graph.edge(unknown_edge); }, "invalid mutable edge lookup throws");
    expect_throws<std::out_of_range>([&] { read.edge(unknown_edge); }, "invalid const edge lookup throws");
    expect_throws<std::out_of_range>([&] { graph.index_of(unknown_vertex); }, "invalid ID conversion throws");
    expect_throws<std::out_of_range>([&] { graph.id_at(1); }, "invalid index conversion throws");
    expect_throws<std::out_of_range>([&] { read.neighbors_at(1); }, "invalid indexed neighbor lookup throws");
    expect_throws<std::out_of_range>([&] { read.neighbors(unknown_vertex); }, "invalid neighbor lookup throws");
    expect_throws<std::out_of_range>([&] { read.endpoints(unknown_edge); }, "invalid endpoint lookup throws");
    expect_throws<std::out_of_range>([&] { graph.remove_vertex(unknown_vertex); }, "invalid vertex removal throws");
    expect_throws<std::out_of_range>([&] { graph.remove_edge(unknown_edge); }, "invalid edge removal throws");
    expect_throws<std::out_of_range>([&] { graph.add_edge(unknown_vertex, a); }, "invalid source is rejected");
    expect_throws<std::out_of_range>([&] { graph.add_edge(a, unknown_vertex); }, "invalid target is rejected");
    if constexpr (graph::Directed<G>) {
        expect_throws<std::out_of_range>([&] { read.in_degree(unknown_vertex); }, "invalid in-degree throws");
        expect_throws<std::out_of_range>([&] { read.out_degree(unknown_vertex); }, "invalid out-degree throws");
    } else {
        expect_throws<std::out_of_range>([&] { read.degree(unknown_vertex); }, "invalid degree throws");
    }

    const auto first = graph.add_edge(a, a);
    expect(first == EdgeId{0} && read.vertex_count() == 1 && read.edge_count() == 1 && read.vertex(a) == 2,
        "invalid operations preserve graph contents and ID history");
    graph.remove_vertex(a);
    expect(read.vertex_count() == 0 && read.edge_count() == 0 && !read.contains_edge(first),
        "removing the sole vertex removes its loop once");
}

template <class G>
void test_vertex_and_edge_relocation() {
    G graph;
    const auto a = graph.add_vertex(1);
    const auto b = graph.add_vertex(2);
    const auto c = graph.add_vertex(3);
    const auto parallel_first = graph.add_edge(a, c, 10);
    const auto parallel_second = graph.add_edge(a, c, 10);
    const auto reverse = graph.add_edge(c, a, 20);
    const auto loop = graph.add_edge(c, c, 30);
    const auto into_b = graph.add_edge(a, b, 40);
    const auto from_b = graph.add_edge(b, c, 50);
    const auto at_b = graph.add_edge(b, b, 60);
    graph.remove_vertex(b);

    const auto d = graph.add_vertex(4);
    const G& read = graph;
    expect(c == VertexId{2} && read.index_of(c) == 1 && read.id_at(1) == c && read.id_at(2) == d,
        "vertex index is compacted without changing the surviving ID");
    expect(d == VertexId{3} && !read.contains_vertex(b), "removed vertex ID cannot be reused");
    expect(!read.contains_edge(into_b) && !read.contains_edge(from_b) && !read.contains_edge(at_b),
        "removing a vertex removes its incident edges");
    expect(read.endpoints(reverse) == Endpoints{c, a} && read.endpoints(loop) == Endpoints{c, c},
        "reverse edge and loop survive vertex relocation");
    expect(read.endpoints(parallel_first) == Endpoints{a, c}
        && read.endpoints(parallel_second) == Endpoints{a, c}, "both parallel edges survive");

    auto by_id = read.neighbors(a);
    auto by_index = read.neighbors_at(read.index_of(a));
    std::size_t visited = 0;
    while (const auto next = by_index.next()) {
        const auto public_step = by_id.next();
        expect(next->to == 1 && public_step && public_step->to == c && public_step->id == next->id,
            "ID and index neighbors agree after relocation");
        expect(&public_step->data == &next->data && &next->data == &read.edge(next->id),
            "neighbor traversals refer to the same edge data");
        ++visited;
    }
    expect(!by_id.next() && visited == (G::is_directed ? 2u : 3u), "parallel edges are visited separately");

    graph.remove_edge(parallel_first);
    expect(!read.contains_edge(parallel_first) && read.edge(parallel_second) == 10 && read.edge(loop) == 30,
        "removing one parallel edge preserves the remaining edges");
    if constexpr (graph::Directed<G>) {
        expect(read.in_degree(c) == 2 && read.out_degree(c) == 2, "loop counts once per directed degree");
    } else {
        expect(read.degree(c) == 4 && read.degree(a) == 2, "loop counts twice in undirected degree");
    }
    graph.remove_edge(reverse);
    auto c_neighbors = read.neighbors(c);
    int loops = 0;
    while (const auto step = c_neighbors.next()) {
        if (step->id == loop) {
            expect(step->to == c && &step->data == &read.edge(loop), "relocated loop refers to its vertex and data");
            ++loops;
        }
    }
    expect(loops == 1, "relocated loop is visited exactly once");
    if constexpr (graph::Undirected<G>) {
        expect(read.degree(c) == 3, "surviving parallel edge and loop contribute three to degree");
    }
    graph.remove_edge(loop);
    expect(read.edge_count() == 1 && read.contains_edge(parallel_second), "relocated loop can be deleted by its ID");

    graph.vertex(c) = 300;
    graph.edge(parallel_second) = 111;
    expect(read.vertex(c) == 300 && read.edge(parallel_second) == 111, "mutable lookup accesses user data");
    graph.clear();
    expect(!read.vertices().next() && !read.edges().next() && !read.contains_vertex(c)
        && !read.contains_edge(parallel_second), "clear invalidates IDs and empties traversals");
    const auto fresh = graph.add_vertex();
    expect(fresh == VertexId{4} && graph.add_edge(fresh, fresh) == EdgeId{7}, "clear preserves both ID sequences");
}

template <graph::Graph G>
void test_indexed_paths() {
    G graph;
    const auto start = graph.add_vertex();
    const auto removed = graph.add_vertex();
    const auto middle = graph.add_vertex();
    const auto finish = graph.add_vertex();
    const auto moved = graph.add_vertex();
    graph.add_edge(start, middle);
    graph.add_edge(middle, moved);
    graph.add_edge(moved, finish);
    graph.add_edge(start, removed);
    graph.add_edge(removed, finish);

    const auto removed_index = graph.index_of(removed);
    const auto old_index = graph.index_of(moved);
    graph.remove_vertex(removed);
    const auto isolated = graph.add_vertex();
    const G& read = graph;
    expect(read.index_of(moved) == removed_index && read.id_at(old_index) == isolated,
        "removed slot is filled by a route vertex and its old slot by an isolated vertex");

    const auto check_paths = [&](VertexId source, VertexId target, int expected_distance) {
        std::vector<int> by_index(read.vertex_count(), -1);
        std::vector<VertexIndex> indices{read.index_of(source)};
        by_index.at(indices.front()) = 0;
        for (std::size_t position = 0; position < indices.size(); ++position) {
            const auto from = indices[position];
            auto cursor = read.neighbors_at(from);
            while (const auto step = cursor.next()) {
                if (auto& distance = by_index.at(step->to); distance < 0) {
                    distance = by_index.at(from) + 1;
                    indices.push_back(step->to);
                }
            }
        }

        std::map<std::uint32_t, int> by_id{{source.value, 0}};
        std::vector<VertexId> ids{source};
        for (std::size_t position = 0; position < ids.size(); ++position) {
            const auto from = ids[position];
            auto cursor = read.neighbors(from);
            while (const auto step = cursor.next()) {
                if (by_id.emplace(step->to.value, by_id.at(from.value) + 1).second) {
                    ids.push_back(step->to);
                }
            }
        }

        auto vertices = read.vertices();
        while (const auto vertex = vertices.next()) {
            const auto distance = by_id.find(vertex->value);
            expect(by_index.at(read.index_of(*vertex)) == (distance == by_id.end() ? -1 : distance->second),
                "multi-hop reachability and distances agree between both traversals");
        }
        expect(by_index.at(read.index_of(target)) == expected_distance
            && by_index.at(read.index_of(isolated)) == -1, "distances match the route after removing the shortcut");
    };

    check_paths(start, finish, 3);
    check_paths(finish, start, G::is_directed ? -1 : 3);
}

template <template <class, class> class G>
void test_move_only_data() {
    G<OwnedData, OwnedData> graph;
    const auto a = graph.add_vertex(OwnedData(0));
    const auto b = graph.add_vertex(OwnedData(1));
    const auto c = graph.add_vertex(OwnedData(2));
    const auto loop = graph.add_edge(c, c, OwnedData(3));
    const auto first_edge = graph.add_edge(a, c, OwnedData(4));
    auto last = c;
    for (int value = 5; value < 150; ++value) {
        last = graph.add_vertex(OwnedData(value));
        graph.add_edge(a, last, OwnedData(value * 2));
    }
    graph.remove_vertex(b);
    graph.remove_edge(first_edge);
    expect(*graph.vertex(c).value == 2 && *graph.edge(loop).value == 3, "move-only payload survives growth and erasure");
    expect(graph.index_of(last) == 1 && *graph.vertex(last).value == 149, "moved vertex keeps its move-only payload");
    expect(graph.neighbors(c).next()->data.value.get() == graph.edge(loop).value.get(),
        "traversal preserves move-only ownership");
}

template <template <class, class> class G>
void test_copy_fallback() {
    G<CopyFallback, CopyFallback> graph;
    const auto a = graph.add_vertex(CopyFallback(1));
    const auto b = graph.add_vertex(CopyFallback(2));
    const auto original = graph.add_edge(a, b, CopyFallback(3));
    for (int value = 4; value < 30; ++value) {
        graph.add_vertex(CopyFallback(value));
        graph.add_edge(a, b, CopyFallback(value * 2));
    }
    const auto edge_count = graph.edge_count();
    CopyFallback::reject_copy = true;
    expect_throws<std::runtime_error>([&] { graph.add_edge(a, b, CopyFallback(42)); }, "failed edge copy is reported");
    expect_throws<std::runtime_error>([&] { graph.add_vertex(CopyFallback(42)); }, "failed vertex copy is reported");
    CopyFallback::reject_copy = false;
    expect(graph.edge_count() == edge_count && graph.edge(original).value == 3
        && graph.endpoints(original) == Endpoints{a, b}, "failed copies preserve graph topology and data");
    expect(graph.add_edge(a, b, CopyFallback(44)).value == edge_count, "failed edge copy consumes no ID");
    expect(graph.add_vertex(CopyFallback(44)) == VertexId{28}, "failed vertex copy consumes no ID");
}

void test_directed_relocation_of_many_incoming_edges() {
    Directed graph;
    const auto spare = graph.add_vertex();
    std::vector<VertexId> sources;
    std::vector<EdgeId> edges;
    for (int count = 0; count < 5000; ++count) {
        sources.push_back(graph.add_vertex(count));
    }
    const auto target = graph.add_vertex();
    for (const auto source : sources) {
        edges.push_back(graph.add_edge(source, target));
    }
    graph.remove_vertex(spare);
    expect(graph.id_at(0) == target && graph.in_degree(target) == edges.size(), "high-degree vertex moves intact");
    for (std::size_t position = 0; position < sources.size(); ++position) {
        const auto source = sources[position];
        const auto edge = edges[position];
        const auto indexed = graph.neighbors_at(graph.index_of(source)).next();
        expect(graph.endpoints(edge) == Endpoints{source, target} && indexed && indexed->id == edge
            && indexed->to == 0, "every incoming edge points to the relocated index");
    }
}

void test_undirected_arc_relocation() {
    Undirected graph;
    const auto a = graph.add_vertex();
    const auto b = graph.add_vertex();
    const auto c = graph.add_vertex();
    const auto parallel_first = graph.add_edge(a, c, 10);
    const auto parallel_second = graph.add_edge(a, c, 10);
    const auto loop = graph.add_edge(c, c, 30);
    graph.remove_vertex(b);
    graph.remove_edge(parallel_first);
    expect(graph.degree(c) == 3, "one parallel edge and one loop remain after relocation");
    auto from_c = graph.neighbors(c);
    int seen = 0;
    while (const auto step = from_c.next()) {
        expect((step->id == loop && step->to == c) || (step->id == parallel_second && step->to == a),
            "relocated undirected arcs refer to the proper edges");
        expect(&step->data == &graph.edge(step->id), "both directions share edge data");
        ++seen;
    }
    expect(seen == 2, "one arc per remaining incident edge");
    graph.remove_edge(loop);
    expect(graph.degree(c) == 1 && graph.degree(a) == 1 && graph.contains_edge(parallel_second),
        "loop arc and edge positions were repaired before deletion");
}

} // namespace

int main() {
    return graph_tests::run([] {
        test_empty_and_invalid<Directed>();
        test_empty_and_invalid<Undirected>();
        test_vertex_and_edge_relocation<Directed>();
        test_vertex_and_edge_relocation<Undirected>();
        test_indexed_paths<Directed>();
        test_indexed_paths<Undirected>();
        test_move_only_data<graph::DirectedGraph>();
        test_move_only_data<graph::UndirectedGraph>();
        test_copy_fallback<graph::DirectedGraph>();
        test_copy_fallback<graph::UndirectedGraph>();
        test_directed_relocation_of_many_incoming_edges();
        test_undirected_arc_relocation();
    });
}
