#pragma once

#include <algorithm>
#include <cstddef>
#include <deque>
#include <limits>
#include <stdexcept>
#include <utility>

namespace search {

template <graph::Graph G>
std::optional<std::vector<graph::EdgeId>> bfs(const G& graph, graph::VertexId from, graph::VertexId to) {
    const auto start = graph.index_of(from);
    const auto goal = graph.index_of(to);
    const auto vertex_count = graph.vertex_count();
    if (start >= vertex_count || goal >= vertex_count) throw std::out_of_range("invalid BFS vertex");
    if (start == goal) return std::vector<graph::EdgeId>{};

    struct Predecessor {
        graph::VertexIndex from;
        graph::EdgeId edge;
    };

    constexpr auto unseen = std::numeric_limits<graph::VertexIndex>::max();
    std::vector<Predecessor> previous(vertex_count, Predecessor{unseen, {}});
    previous[start].from = start;
    std::vector<graph::VertexIndex> queue{start};
    for (std::size_t head = 0; head < queue.size(); ++head) {
        const auto current = queue[head];
        auto&& neighbors = graph.neighbors_at(current);
        while (const auto edge = std::forward<decltype(neighbors)>(neighbors).next()) {
            if (previous[edge->to].from != unseen) continue;

            // В FIFO первый путь до вершины имеет минимальное число рёбер.
            previous[edge->to] = {current, edge->id};
            if (edge->to == goal) {
                std::vector<graph::EdgeId> path;
                for (auto index = goal; index != start; index = previous[index].from) {
                    path.push_back(previous[index].edge);
                }
                std::reverse(path.begin(), path.end());
                return path;
            }
            queue.push_back(edge->to);
        }
    }
    return std::nullopt;
}

template <graph::Graph G>
std::vector<graph::VertexId> dfs(const G& graph, graph::VertexId start) {
    const auto first = graph.index_of(start);
    const auto vertex_count = graph.vertex_count();
    if (first >= vertex_count) throw std::out_of_range("invalid DFS vertex");

    using Neighbors = decltype(graph.neighbors_at(first));
    struct Frame {
        Neighbors neighbors;

        Frame(const G& graph, graph::VertexIndex index) : neighbors(graph.neighbors_at(index)) {}
    };

    // Курсор хранит позицию в смежности; при углублении не переносим кадры.
    std::deque<Frame> stack;
    std::vector<bool> visited(vertex_count);
    std::vector<graph::VertexId> order;
    const auto enter = [&](graph::VertexIndex index) {
        visited[index] = true;
        order.push_back(graph.id_at(index));
        stack.emplace_back(graph, index);
    };

    enter(first);
    while (!stack.empty()) {
        const auto edge = std::forward<Neighbors>(stack.back().neighbors).next();
        if (!edge) {
            stack.pop_back();
        } else if (!visited[edge->to]) {
            enter(edge->to);
        }
    }
    return order;
}

} // namespace search
