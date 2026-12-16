#pragma once

#include "worldgen/world.hpp"

#include <algorithm>
#include <cstddef>
#include <functional>
#include <limits>
#include <map>
#include <utility>
#include <vector>

namespace worldgen {

struct Connectivity {
    std::size_t weak_components{};
    std::size_t strong_components{};
    std::vector<std::size_t> bridges;
};

inline Connectivity analyze(const World& world) {
    if (world.systems.size() > 2048) throw std::length_error("connectivity world capacity");
    const auto n = world.systems.size();
    std::map<spatial::Id, std::size_t> by_id;
    for (std::size_t i = 0; i < n; ++i)
        if (!by_id.emplace(world.systems[i].location.id, i).second) throw std::invalid_argument("world repeated ID");
    using Peer = std::pair<std::size_t, std::size_t>;
    std::vector<std::vector<Peer>> projection(n);
    std::vector<std::vector<std::size_t>> directed(n), reverse(n);
    for (std::size_t i = 0; i < world.connections.size(); ++i) {
        const auto& edge = world.connections[i];
        const auto a = by_id.at(edge.a), b = by_id.at(edge.b);
        if (!edge.enabled || !(edge.a_to_b || edge.b_to_a)) continue;
        projection[a].emplace_back(b, i);
        projection[b].emplace_back(a, i);
        if (edge.a_to_b) { directed[a].push_back(b); reverse[b].push_back(a); }
        if (edge.b_to_a) { directed[b].push_back(a); reverse[a].push_back(b); }
    }
    Connectivity result;
    std::vector<std::size_t> time(n), low(n), order;
    std::vector<bool> seen(n);
    std::size_t clock{};
    const auto bridges = [&](auto&& self, std::size_t v, std::size_t parent_edge) -> void {
        low[v] = time[v] = ++clock;
        for (const auto& [to, edge] : projection[v]) {
            if (edge == parent_edge) continue;
            if (!time[to]) {
                self(self, to, edge);
                if (low[to] > time[v]) result.bridges.push_back(edge);
                low[v] = std::min(low[v], low[to]);
            } else low[v] = std::min(low[v], time[to]);
        }
    };
    const auto finish = [&](auto&& self, std::size_t v) -> void {
        seen[v] = true;
        for (auto to : directed[v]) if (!seen[to]) self(self, to);
        order.push_back(v);
    };
    const auto mark = [&](auto&& self, std::size_t v) -> void {
        seen[v] = true;
        for (auto to : reverse[v]) if (!seen[to]) self(self, to);
    };
    // Рекурсия ограничена проверенным размером каталога, а не произвольным вводом.
    for (std::size_t i = 0; i < n; ++i) {
        if (!time[i]) {
            ++result.weak_components;
            bridges(bridges, i, std::numeric_limits<std::size_t>::max());
        }
        if (!seen[i]) finish(finish, i);
    }
    std::fill(seen.begin(), seen.end(), false);
    for (auto i = order.rbegin(); i != order.rend(); ++i) if (!seen[*i]) {
        ++result.strong_components;
        mark(mark, *i);
    }
    std::ranges::sort(result.bridges);
    return result;
}

} // namespace worldgen
