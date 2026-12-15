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
};


// Timed Dijkstra probe on a bounded positive-weight grid. GCC -std=c++20 -O3 -DNDEBUG -Iinclude
struct Entry {
    double priority;
    double cost;
    Index index;

    bool operator<(const Entry& other) const {
        if (priority != other.priority) return priority < other.priority;
        if (cost != other.cost) return cost < other.cost;
        return index < other.index;
    }
};

struct Greater {
    bool operator()(const Entry& a, const Entry& b) const { return b < a; }
};

using StandardQueue = std::priority_queue<Entry, std::vector<Entry>, Greater>;

volatile std::size_t runtime_arity = 2;

// Same sift strategy as LR2-3, vector storage for all variants.
template <std::size_t fixed>
class Heap {
    private:
        std::vector<Entry> data;
        const std::size_t arity = fixed ? fixed : runtime_arity;

    public:
        bool empty() const { return data.empty(); }
        Entry top() const { return data.front(); }

        void push(Entry value) {
            auto i = data.size();
            data.push_back(value);
            while (i > 0) {
                auto p = (i - 1) / arity;
                if (!(value < data[p])) break;
                data[i] = data[p];
                i = p;
            }
            data[i] = value;
        }

        void pop() {
            auto value = data.back();
            data.pop_back();
            if (data.empty()) return;
            std::size_t i = 0;
            while (true) {
                auto first = i * arity + 1;
                if (first >= data.size()) break;
                auto best = first;
                auto last = std::min(first + arity, data.size());
                for (auto child = first + 1; child < last; ++child) {
                    if (data[child] < data[best]) best = child;
                }
                if (!(data[best] < value)) break;
                data[i] = data[best];
                i = best;
            }
            data[i] = value;
        }
};
struct Result {
    std::uint64_t hash = 0;
    std::size_t visited = 0;
    bool operator==(const Result&) const = default;
};


template <class Queue>
void search(const Graph& graph, Rows& values, std::vector<Index>& touched, Query q, Result& result) {
    auto [start, target] = q;
    Queue queue;
    for (auto i : touched) values.previous(i) = none;
    touched.clear();
    touched.push_back(start);
    values.set(start, {0, start, {}});
    queue.push({0, 0, start});
    ++result.visited;
    while (!queue.empty()) {
        auto [priority, cost, current] = queue.top();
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
                touched.push_back(next);
            } else if (values.cost(next) <= candidate) {
                continue;
            }
            values.set(next, {candidate, current, step->id});
            queue.push({candidate, candidate, next});
        }
    }
    std::abort();
}


template <class Queue>
Result batch(const Graph& graph, const Queries& queries) {
    Result result;
    std::vector<Index> touched;
    Rows storage;
    for (auto q : queries) search<Queue>(graph, storage, touched, q, result);
    return result;
}

void measure(const Graph& graph, const Queries& queries) {
    using Clock = std::chrono::steady_clock;
    const std::array methods = {batch<StandardQueue>, batch<Heap<2>>, batch<Heap<4>>, batch<Heap<8>>, batch<Heap<0>>};
    std::array<std::vector<double>, 5> times;
    const auto expected = methods.front()(graph, queries);
    std::cout << "queries=" << queries.size() << " discovered=" << double(expected.visited)/queries.size()
              << " hash=" << expected.hash << "\n";
    for (int round = -1; round < 15; ++round) {
        for (int j = 0; j < 5; ++j) {
            int k = (j + 5 + round) % 5;
            auto begin = Clock::now();
            auto result = methods[k](graph, queries);
            auto end = Clock::now();
            if (result != expected) std::abort();
            if (round >= 0) times[k].push_back(std::chrono::duration<double, std::micro>(end-begin).count()/queries.size());
        }
    }
    for (auto& series : times) {
        std::sort(series.begin(), series.end());
        std::cout << series[7] << " ";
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
              << "\nstd fixed_2 fixed_4 fixed_8 runtime_2\n";
    measure(graph, near_routes);
    measure(graph, far_routes);
}
