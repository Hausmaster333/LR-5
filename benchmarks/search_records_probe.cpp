#include <graph/graph.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <queue>
#include <random>
#include <utility>
#include <vector>

using Index = graph::VertexIndex;
using Edge = graph::EdgeId;
using Graph = graph::DirectedGraph<double>;
using Query = std::pair<Index, Index>;
using Queries = std::vector<Query>;
constexpr Index none = std::numeric_limits<Index>::max();
constexpr Index side = 256;
constexpr Index count = side * side;

struct Record {
    double cost{};
    Index previous = none;
    Edge transition{};
};

struct Rows {
    std::vector<Record> rows = std::vector<Record>(count);
    double cost(Index i) const { return rows[i].cost; }
    Index& previous(Index i) { return rows[i].previous; }
    Edge edge(Index i) const { return rows[i].transition; }
    void set(Index i, Record r) { rows[i] = r; }
    void reset() { for (auto& row : rows) row.previous = none; }
};

struct Columns {
    std::vector<double> costs = std::vector<double>(count);
    std::vector<Index> parents = std::vector<Index>(count, none);
    std::vector<Edge> edges = std::vector<Edge>(count);
    double cost(Index i) const { return costs[i]; }
    Index& previous(Index i) { return parents[i]; }
    Edge edge(Index i) const { return edges[i]; }
    void set(Index i, Record r) {
        costs[i] = r.cost;
        parents[i] = r.previous;
        edges[i] = r.transition;
    }
    void reset() { std::fill(parents.begin(), parents.end(), none); }
};

enum class Mode { Fresh, Full, Touched };
struct Result {
    std::uint64_t hash = 0;
    std::size_t visited = 0;
    bool operator==(const Result&) const = default;
};

template <class Storage, Mode mode>
void search(const Graph& graph, Storage& values, std::vector<Index>& touched, Query q, Result& result) {
    auto [start, target] = q;
    using Entry = std::pair<double, Index>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    if constexpr (mode == Mode::Full) values.reset();
    if constexpr (mode == Mode::Touched) {
        for (auto i : touched) values.previous(i) = none;
        touched.clear();
        touched.push_back(start);
    }
    values.set(start, {0, start, {}});
    queue.emplace(0, start);
    ++result.visited;
    while (!queue.empty()) {
        auto [cost, current] = queue.top();
        queue.pop();
        if (cost != values.cost(current)) continue;
        if (current == target) {
            result.hash = result.hash * 101 + static_cast<std::uint64_t>(cost);
            for (auto i = target; i != start; i = values.previous(i)) {
                result.hash = result.hash * 1000003 + values.edge(i).value;
            }
            return;
        }
        auto cursor = graph.neighbors_at(current);
        while (auto step = cursor.next()) {
            auto next = step->to;
            double candidate = cost + step->data;
            if (values.previous(next) == none) {
                ++result.visited;
                if constexpr (mode == Mode::Touched) touched.push_back(next);
            } else if (values.cost(next) <= candidate) {
                continue;
            }
            values.set(next, {candidate, current, step->id});
            queue.emplace(candidate, next);
        }
    }
    std::abort();
}

template <class Storage, Mode mode>
Result batch(const Graph& graph, const Queries& queries) {
    Result result;
    std::vector<Index> touched;
    if constexpr (mode == Mode::Fresh) {
        for (auto q : queries) {
            Storage storage;
            search<Storage, mode>(graph, storage, touched, q, result);
        }
    } else {
        Storage storage;
        for (auto q : queries) search<Storage, mode>(graph, storage, touched, q, result);
    }
    return result;
}

void measure(const Graph& graph, const Queries& queries) {
    using Clock = std::chrono::steady_clock;
    const std::array methods = {batch<Rows, Mode::Fresh>, batch<Columns, Mode::Fresh>,
        batch<Rows, Mode::Full>, batch<Columns, Mode::Full>,
        batch<Rows, Mode::Touched>, batch<Columns, Mode::Touched>};
    std::array<std::vector<double>, 6> times;
    const auto expected = methods.front()(graph, queries);
    std::cout << "queries=" << queries.size() << " discovered=" << double(expected.visited)/queries.size()
              << " hash=" << expected.hash << "\n";
    for (int round = -1; round < 9; ++round) {
        for (int j = 0; j < 6; ++j) {
            int k = (j + 6 + round) % 6;
            auto begin = Clock::now();
            auto result = methods[k](graph, queries);
            auto end = Clock::now();
            if (result != expected) std::abort();
            if (round >= 0) times[k].push_back(std::chrono::duration<double, std::micro>(end-begin).count()/queries.size());
        }
    }
    for (auto& series : times) {
        std::sort(series.begin(), series.end());
        std::cout << series[4] << " ";
    }
    std::cout << "us/query\n";
}

int main() {
    Graph graph;
    std::mt19937 rng(3412);
    for (Index i = 0; i < count; ++i) graph.add_vertex();
    auto connect = [&](Index a, Index b) {
        graph.add_edge({a}, {b}, 1 + rng()%9);
        graph.add_edge({b}, {a}, 1 + rng()%9);
    };
    for (Index i = 0; i < count; ++i) {
        if (i%side + 1 < side) connect(i,i+1);
        if (i+side < count) connect(i,i+side);
    }
    Queries near_routes, far_routes;
    for (int j = 0; j < 160; ++j) {
        Index s = (20 + rng()%216)*side + 20 + rng()%216;
        near_routes.emplace_back(s, s + 3*side + 3);
    }
    for (int j = 0; j < 5; ++j) {
        Index s = (rng()%40)*side + rng()%40;
        far_routes.emplace_back(s, count-1-s);
    }
    std::cout << "GCC " << __VERSION__ << " V=" << graph.vertex_count() << " E=" << graph.edge_count()
              << "\nfresh_rows fresh_columns full_rows full_columns touched_rows touched_columns\n";
    measure(graph, near_routes);
    measure(graph, far_routes);
}
