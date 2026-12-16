#include <containers/binary_heap.hpp>
#include <graph/graph.hpp>
#include <search/algorithms.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <optional>
#include <queue>
#include <random>
#include <set>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using graph::EdgeId;
using graph::VertexId;
using search::StateIndex;

constexpr std::size_t repetitions = 7;

struct Row {
    std::string_view experiment;
    std::string_view implementation;
    std::string_view scenario;
    std::uint32_t seed;
    std::size_t sample;
    std::size_t vertices{};
    std::size_t edges{};
    std::size_t parallel_edges{};
    std::size_t k{};
    std::size_t queries{};
    std::size_t heap_initial{};
    std::size_t heap_pairs{};
    std::size_t completed{};
    std::size_t routes{};
    std::size_t searches{};
    std::size_t expanded{};
    std::size_t edge_checks{};
    std::size_t peak_queue{};
    std::size_t peak_candidates{};
    std::uint64_t total_cost{};
    std::uint64_t elapsed_ns{};
    std::uint64_t checksum{};
};

void emit(const Row& r) {
    std::cout << r.experiment << ',' << r.implementation << ',' << r.scenario << ',' << r.seed << ',' << r.sample
        << ',' << r.vertices << ',' << r.edges << ',' << r.parallel_edges << ',' << r.k << ',' << r.queries
        << ',' << r.heap_initial << ',' << r.heap_pairs << ',' << r.completed << ',' << r.routes << ','
        << r.searches << ',' << r.expanded << ',' << r.edge_checks << ',' << r.peak_queue << ','
        << r.peak_candidates << ',' << r.total_cost << ',' << r.elapsed_ns << ',' << r.checksum << '\n';
}

std::uint64_t elapsed(Clock::time_point begin, Clock::time_point end) {
    return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(end - begin).count());
}

void mix(std::uint64_t& checksum, std::uint64_t value) {
    checksum = checksum * 1099511628211ULL + value;
}

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

using Graph = graph::DirectedGraph<int>;
using Route = search::SearchResult<EdgeId, int>;
using Step = search::SearchStep<EdgeId, int>;
using Solver = search::SearchSolver<EdgeId, int>;

struct GraphSpec {
    std::string_view name;
    std::uint32_t vertices;
    std::size_t extra_per_vertex;
    std::size_t parallel_every;
    std::uint32_t seed;
};

struct InputEdge {
    StateIndex from;
    StateIndex to;
    EdgeId id;
    int weight;
};

struct Topology {
    const GraphSpec& spec;
    Graph graph;
    std::vector<VertexId> vertices;
    std::vector<InputEdge> edges;
    std::vector<std::pair<StateIndex, StateIndex>> queries;
    std::size_t parallel_edges{};

    explicit Topology(const GraphSpec& config, std::size_t query_count) : spec(config) {
        std::mt19937 endpoints(spec.seed);
        std::mt19937 weights(spec.seed ^ 0x6451d239U);
        std::mt19937 duplicates(spec.seed ^ 0x68af4c5cU);
        std::mt19937 requests(spec.seed ^ 0x341e6bdfU);
        std::set<std::pair<StateIndex, StateIndex>> unique_pairs;
        for (std::size_t i = 0; i < spec.vertices; ++i) vertices.push_back(graph.add_vertex());
        const auto add = [&](StateIndex from, StateIndex to) {
            const auto weight = 1 + static_cast<int>(weights() % 50);
            edges.push_back({from, to, graph.add_edge(vertices[from], vertices[to], weight), weight});
        };

        // Кольцо гарантирует достижимость; остальные рёбра строятся до таймера.
        for (StateIndex i = 0; i < spec.vertices; ++i) {
            const auto next = (i + 1) % spec.vertices;
            unique_pairs.emplace(i, next);
            add(i, next);
        }
        for (std::size_t i = 0; i < spec.vertices * spec.extra_per_vertex; ++i) {
            StateIndex from;
            StateIndex to;
            do {
                from = static_cast<StateIndex>(endpoints() % spec.vertices);
                to = static_cast<StateIndex>(endpoints() % spec.vertices);
            } while (from == to || !unique_pairs.emplace(from, to).second);

            // Одинаковый seed оставляет веса и запросы прежними, меняем только концы дублей.
            if (spec.parallel_every != 0 && (i + 1) % spec.parallel_every == 0) {
                const auto edge = edges[duplicates() % edges.size()];
                from = edge.from;
                to = edge.to;
                ++parallel_edges;
            }
            add(from, to);
        }
        for (std::size_t i = 0; i < query_count; ++i) {
            const auto from = static_cast<StateIndex>(requests() % spec.vertices);
            auto to = static_cast<StateIndex>(requests() % spec.vertices);
            if (to == from) to = (to + 1) % spec.vertices;
            queries.emplace_back(from, to);
        }
    }

    Row row(std::string_view experiment, std::string_view implementation, std::size_t sample) const {
        Row result{experiment, implementation, spec.name, spec.seed, sample};
        result.vertices = vertices.size();
        result.edges = edges.size();
        result.parallel_edges = parallel_edges;
        result.queries = queries.size();
        return result;
    }
};

struct ListCursor {
    const std::vector<InputEdge>& edges;
    StateIndex from;
    std::size_t offset = 0;

    std::optional<Step> next() {
        while (offset != edges.size()) {
            const auto& edge = edges[offset++];
            if (edge.from == from) return Step{edge.to, edge.id, edge.weight};
        }
        return std::nullopt;
    }
};

struct AdjacencyCursor {
    Graph::IndexedNeighbors edges;

    std::optional<Step> next() {
        const auto edge = edges.next();
        if (!edge) return std::nullopt;
        return Step{edge->to, edge->id, edge->data};
    }
};

template <bool Indexed>
struct Query {
    using Transition = EdgeId;
    using Cost = int;

    const Topology& topology;
    StateIndex from;
    StateIndex to;

    StateIndex start() const { return from; }
    bool is_goal(StateIndex index) const { return index == to; }
    auto neighbors(StateIndex index) const {
        if constexpr (Indexed) {
            return AdjacencyCursor{topology.graph.neighbors_at(index)};
        } else {
            return ListCursor{topology.edges, index};
        }
    }
};

struct DijkstraRun {
    std::vector<Route> results;
    std::uint64_t elapsed_ns;
};

template <bool Indexed>
DijkstraRun run_dijkstra(const Topology& topology, Solver& solver) {
    std::vector<Route> results;
    results.reserve(topology.queries.size());
    const auto begin = Clock::now();
    for (const auto& [from, to] : topology.queries) {
        results.push_back(solver.dijkstra(Query<Indexed>{topology, from, to}));
    }
    const auto end = Clock::now();
    return {std::move(results), elapsed(begin, end)};
}

void verify_routes(const DijkstraRun& left, const DijkstraRun& right) {
    require(left.results.size() == right.results.size(), "different query counts");
    for (std::size_t i = 0; i < left.results.size(); ++i) {
        const auto& a = left.results[i];
        const auto& b = right.results[i];
        require(a.is_found() && b.is_found() && a.cost == b.cost && a.path == b.path
                && a.metrics.expanded == b.metrics.expanded && a.metrics.transitions_checked == b.metrics.transitions_checked,
            "edge list and adjacency disagree");
    }
}

void emit_dijkstra(const Topology& input, const DijkstraRun& run, std::size_t sample, bool indexed) {
    auto row = input.row("dijkstra", indexed ? "adjacency" : "edge_list", sample);
    row.elapsed_ns = run.elapsed_ns;
    for (const auto& result : run.results) {
        ++row.searches;
        ++row.completed;
        ++row.routes;
        row.expanded += result.metrics.expanded;
        row.peak_queue = std::max(row.peak_queue, result.metrics.peak_queue_size);
        // В обоих вариантах каждое раскрытие заканчивает обход до конца.
        row.edge_checks += indexed ? result.metrics.transitions_checked : result.metrics.expanded * input.edges.size();
        row.total_cost += static_cast<std::uint64_t>(result.cost);
        mix(row.checksum, static_cast<std::uint64_t>(result.cost));
        for (const auto id : result.path) mix(row.checksum, id.value);
    }
    emit(row);
}

void benchmark_dijkstra(const Topology& topology) {
    Solver indexed;
    Solver linear;
    const auto expected = run_dijkstra<true>(topology, indexed);
    verify_routes(expected, run_dijkstra<false>(topology, linear));
    for (std::size_t sample = 1; sample <= repetitions; ++sample) {
        DijkstraRun adjacent{};
        DijkstraRun scanned{};
        if (sample % 2 == 0) {
            adjacent = run_dijkstra<true>(topology, indexed);
            scanned = run_dijkstra<false>(topology, linear);
        } else {
            scanned = run_dijkstra<false>(topology, linear);
            adjacent = run_dijkstra<true>(topology, indexed);
        }
        verify_routes(expected, adjacent);
        verify_routes(expected, scanned);
        emit_dijkstra(topology, adjacent, sample, true);
        emit_dijkstra(topology, scanned, sample, false);
    }
}

struct QueueEntry {
    std::uint32_t priority;
    std::uint32_t cost;
    std::uint32_t index;

    auto operator<=>(const QueueEntry&) const = default;
};

struct StandardHeap {
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> entries;

    void push(QueueEntry entry) { entries.push(entry); }

    QueueEntry pop() {
        const auto entry = entries.top();
        entries.pop();
        return entry;
    }
};

struct HeapRun {
    std::uint64_t elapsed_ns;
    std::uint64_t checksum;
};

template <class Heap>
HeapRun run_heap(const std::vector<QueueEntry>& initial, const std::vector<QueueEntry>& inputs) {
    constexpr std::size_t burst = 4;
    Heap heap;
    for (const auto entry : initial) heap.push(entry);
    for (std::size_t i = 0; i < burst; ++i) heap.push({});
    for (std::size_t i = 0; i < burst; ++i) (void)heap.pop();

    std::uint64_t checksum{};
    const auto add_to_checksum = [&](QueueEntry entry) {
        mix(checksum, entry.priority);
        mix(checksum, entry.cost);
        mix(checksum, entry.index);
    };
    const auto begin = Clock::now();
    for (std::size_t i = 0; i < inputs.size(); i += burst) {
        for (std::size_t j = 0; j < burst; ++j) heap.push(inputs[i + j]);
        for (std::size_t j = 0; j < burst; ++j) add_to_checksum(heap.pop());
    }
    const auto end = Clock::now();
    for (std::size_t j = 0; j < initial.size(); ++j) add_to_checksum(heap.pop());
    return {elapsed(begin, end), checksum};
}

void benchmark_heap(std::size_t initial_size, std::uint32_t seed) {
    using OwnHeap = containers::BinaryMinHeap<QueueEntry>;
    constexpr std::size_t pairs = 65536;
    std::mt19937 random(seed);
    const auto make_entry = [&] {
        const auto cost = static_cast<std::uint32_t>(random() % 4096);
        return QueueEntry{cost + static_cast<std::uint32_t>(random() % 4096),
            cost, static_cast<std::uint32_t>(random())};
    };
    std::vector<QueueEntry> initial(initial_size);
    std::vector<QueueEntry> inputs(pairs);
    std::generate(initial.begin(), initial.end(), make_entry);
    std::generate(inputs.begin(), inputs.end(), make_entry);

    const auto expected = run_heap<StandardHeap>(initial, inputs).checksum;
    require(run_heap<OwnHeap>(initial, inputs).checksum == expected, "heap warmup sequence differs");
    for (std::size_t sample = 1; sample <= repetitions; ++sample) {
        HeapRun own{};
        HeapRun standard{};
        if (sample % 2 == 0) {
            own = run_heap<OwnHeap>(initial, inputs);
            standard = run_heap<StandardHeap>(initial, inputs);
        } else {
            standard = run_heap<StandardHeap>(initial, inputs);
            own = run_heap<OwnHeap>(initial, inputs);
        }
        const auto emit_run = [&](std::string_view implementation, HeapRun run) {
            require(run.checksum == expected, "heap sequence differs");
            Row row{"heap", implementation, "burst_4", seed, sample};
            row.heap_initial = initial_size;
            row.heap_pairs = inputs.size();
            row.completed = 1;
            row.peak_queue = initial_size + 4;
            row.elapsed_ns = run.elapsed_ns;
            row.checksum = run.checksum;
            emit(row);
        };
        emit_run("binary_heap", own);
        emit_run("std_priority_queue", standard);
    }
}

using YenRoutes = std::vector<search::YenResult<int>>;

struct YenRun {
    YenRoutes results;
    std::uint64_t elapsed_ns;
};

YenRun run_yen(const Topology& topology, std::size_t k) {
    YenRoutes results;
    results.reserve(topology.queries.size());
    const auto begin = Clock::now();
    for (const auto& [from, to] : topology.queries) {
        results.push_back(search::yen(topology.graph, topology.vertices[from], topology.vertices[to], k));
    }
    const auto end = Clock::now();
    return {std::move(results), elapsed(begin, end)};
}

void benchmark_yen(const Topology& topology) {
    constexpr std::array<std::size_t, 3> sizes{1, 3, 8};
    const auto expected = run_yen(topology, sizes.back());
    for (std::size_t i = 0; i < topology.queries.size(); ++i) {
        const auto [from, to] = topology.queries[i];
        const auto first = search::dijkstra(topology.graph, topology.vertices[from], topology.vertices[to]);
        require(first.is_found() && !expected.results[i].routes.empty()
                && first.cost == expected.results[i].routes[0].cost && first.path == expected.results[i].routes[0].path,
            "first Yen route differs from Dijkstra");
    }

    for (std::size_t sample = 1; sample <= repetitions; ++sample) {
        for (std::size_t step = 0; step < sizes.size(); ++step) {
            const auto k = sizes[(step + sample - 1) % sizes.size()];
            const auto run = run_yen(topology, k);
            auto row = topology.row("alternatives", "yen", sample);
            row.k = k;
            row.elapsed_ns = run.elapsed_ns;
            for (std::size_t i = 0; i < run.results.size(); ++i) {
                const auto& result = run.results[i];
                const auto& reference = expected.results[i];
                const auto size = std::min(k, reference.routes.size());
                require(result.routes.size() == size
                        && result.status == (size == k ? search::YenStatus::Complete : search::YenStatus::Exhausted),
                    "Yen did not return the expected benchmark prefix");
                row.completed += result.status == search::YenStatus::Complete;
                row.searches += result.metrics.searches;
                row.expanded += result.metrics.expanded;
                row.edge_checks += result.metrics.edges_checked;
                row.peak_candidates = std::max(row.peak_candidates, result.metrics.peak_candidates);
                for (std::size_t j = 0; j < size; ++j) {
                    const auto& route = result.routes[j];
                    require(route.cost == reference.routes[j].cost && route.path == reference.routes[j].path,
                        "Yen benchmark is not reproducible");
                    ++row.routes;
                    row.total_cost += static_cast<std::uint64_t>(route.cost);
                    mix(row.checksum, static_cast<std::uint64_t>(route.cost));
                    for (const auto id : route.path) mix(row.checksum, id.value);
                }
            }
            emit(row);
        }
    }
}

} // namespace

int main() {
    try {
        std::cout << "experiment,implementation,scenario,seed,sample,vertices,edges,parallel_edges,k,queries,"
            "heap_initial,heap_pairs,completed,routes,searches,expanded,edge_checks,peak_queue,peak_candidates,"
            "total_cost,elapsed_ns,checksum\n";

        constexpr GraphSpec dijkstra_cases[]{
            {"v128_fanout4", 128, 3, 7, 49011},
            {"v512_fanout4", 512, 3, 7, 49012},
            {"v512_fanout11", 512, 10, 5, 49013},
            {"v1024_fanout4", 1024, 3, 7, 49014},
        };
        for (const auto& spec : dijkstra_cases) benchmark_dijkstra(Topology(spec, 8));

        benchmark_heap(64, 49021);
        benchmark_heap(4096, 49022);
        benchmark_heap(32768, 49023);

        constexpr GraphSpec yen_cases[]{
            {"v96_fanout4", 96, 3, 0, 49031},
            {"v96_fanout4_parallel", 96, 3, 5, 49031},
            {"v256_fanout4_parallel", 256, 3, 5, 49032},
            {"v256_fanout11_parallel", 256, 10, 5, 49032},
        };
        for (const auto& spec : yen_cases) benchmark_yen(Topology(spec, 6));
    } catch (const std::exception& error) {
        std::cerr << "Benchmark verification failed: " << error.what() << '\n';
        return 1;
    }
}
