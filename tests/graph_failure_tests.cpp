#include "graph_test_support.hpp"

#include <containers/dense_storage.hpp>
#include <graph/graph.hpp>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>

namespace {

thread_local int allocations_until_failure = -1;

class FailAllocation {
    public:
        explicit FailAllocation(int passed) noexcept { allocations_until_failure = passed; }
        ~FailAllocation() { allocations_until_failure = -1; }
};

} // namespace

// Подменяем выделение памяти только в этом тестовом процессе.
void* operator new(std::size_t size) {
    if (allocations_until_failure == 0) {
        allocations_until_failure = -1;
        throw std::bad_alloc();
    }
    if (allocations_until_failure > 0) {
        --allocations_until_failure;
    }
    if (void* memory = std::malloc(size == 0 ? 1 : size)) {
        return memory;
    }
    throw std::bad_alloc();
}

void operator delete(void* memory) noexcept {
    std::free(memory);
}

void operator delete(void* memory, std::size_t) noexcept {
    std::free(memory);
}

namespace {

using graph_tests::expect;

struct Id {
    std::uint32_t value;
};

template <class Action>
bool allocation_fails(int attempt, Action action) {
    try {
        const FailAllocation failure(attempt);
        action();
        return false;
    } catch (const std::bad_alloc&) {
        return true;
    }
}

void test_dense_storage_allocation_failure() {
    using Storage = containers::DenseStorage<int, Id>;
    Storage probe;
    probe.emplace(7);
    // У некоторых реализаций после первой вставки ещё есть свободная ёмкость.
    while (!allocation_fails(0, [&] { probe.emplace(7); })) {}
    const Id next{static_cast<std::uint32_t>(probe.size())};
    for (int attempt = 0; ; ++attempt) {
        Storage values;
        for (std::uint32_t index = 0; index < next.value; ++index) {
            values.emplace(7);
        }
        if (!allocation_fails(attempt, [&] { values.emplace(8); })) {
            expect(attempt > 0 && values.get(next) == 8, "insertion encounters a failure before success");
            return;
        }

        expect(values.size() == next.value && values.contains(Id{0}) && values.get(Id{0}) == 7
            && values.index_of(Id{0}) == 0 && !values.contains(next),
            "allocation failure preserves the old value and lookup tables");
        const auto second = values.emplace(9);
        expect(second.value == next.value && values.get(second) == 9, "retry uses the unpublished ID");
    }
}

void test_dense_storage_reserve_failure() {
    for (int attempt = 0; ; ++attempt) {
        containers::DenseStorage<int, Id> values;
        const auto first = values.emplace(7);
        const auto* address = &values.get(first);
        if (!allocation_fails(attempt, [&] { values.reserve(100); })) {
            expect(attempt > 0, "reserve encounters a failure before success");
            expect(values.size() == 1 && values.get(first) == 7, "successful reserve preserves live values");
            return;
        }
        expect(values.size() == 1 && &values.get(first) == address && values.get(first) == 7,
            "failed reserve preserves value and position");
        values.reserve(100);
        expect(values.emplace(9).value == 1, "reserve changes neither the next ID nor the live size");
    }
}

template <graph::Graph G>
void test_edge_allocation_failure(bool loop) {
    for (int attempt = 0; ; ++attempt) {
        G graph;
        const auto a = graph.add_vertex(2);
        const auto b = graph.add_vertex(3);
        const auto c = graph.add_vertex(4);
        const auto d = graph.add_vertex(5);
        const auto existing = graph.add_edge(a, b, 6);
        const auto target = loop ? c : d;
        if (!allocation_fails(attempt, [&] { graph.add_edge(c, target, 7); })) {
            expect(attempt > 0, "edge insertion encounters a failure before success");
            expect(graph.edge_count() == 2 && graph.edge(graph::EdgeId{1}) == 7,
                "successful insertion publishes the new edge");
            return;
        }

        expect(graph.vertex_count() == 4 && graph.edge_count() == 1 && graph.edge(existing) == 6
            && !graph.contains_edge(graph::EdgeId{1}), "failed edge addition preserves old data and ID");
        expect(!graph.neighbors(c).next() && !graph.neighbors(d).next(), "the unsuccessful edge leaves no arcs");
        if constexpr (graph::Directed<G>) {
            expect(graph.in_degree(target) == 0 && graph.out_degree(c) == 0,
                "failed directed edge addition leaves incoming and outgoing lists intact");
        } else {
            expect(graph.degree(c) == 0 && graph.degree(d) == 0,
                "failed undirected edge addition leaves degree and adjacency intact");
        }

        const auto retry = graph.add_edge(c, target, 9);
        expect(retry == graph::EdgeId{1} && graph.edge(retry) == 9, "successful retry uses the unpublished ID");
        expect(graph.endpoints(existing) == graph::Endpoints{a, b}
            && graph.endpoints(retry) == graph::Endpoints{c, target}, "both edges have their correct endpoints");
        graph.remove_vertex(c);
        expect(graph.edge_count() == 1 && graph.contains_edge(existing), "removing the retried edge preserves the original");
    }
}

template <graph::Graph G>
void test_traversal_does_not_allocate() {
    G graph;
    const auto a = graph.add_vertex(2);
    const auto b = graph.add_vertex(3);
    const auto id = graph.add_edge(a, b, 6);
    const FailAllocation failure(0);
    auto vertices = graph.vertices();
    auto edges = graph.edges();
    auto neighbors = graph.neighbors(a);
    auto indexed = graph.neighbors_at(graph.index_of(a));
    expect(vertices.next() == a && vertices.next() == b && !vertices.next(), "vertex traversal without allocation");
    expect(edges.next()->id == id && !edges.next(), "edge traversal without allocation");
    expect(neighbors.next()->to == b && !neighbors.next(), "neighbor traversal without allocation");
    expect(indexed.next()->to == graph.index_of(b) && !indexed.next(), "indexed traversal without allocation");
}

} // namespace

int main() {
    return graph_tests::run([] {
        using Directed = graph::DirectedGraph<int, int>;
        using Undirected = graph::UndirectedGraph<int, int>;
        test_dense_storage_allocation_failure();
        test_dense_storage_reserve_failure();
        test_edge_allocation_failure<Directed>(false);
        test_edge_allocation_failure<Directed>(true);
        test_edge_allocation_failure<Undirected>(false);
        test_edge_allocation_failure<Undirected>(true);
        test_traversal_does_not_allocate<Directed>();
        test_traversal_does_not_allocate<Undirected>();
    });
}
