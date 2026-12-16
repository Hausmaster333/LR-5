#pragma once

#include "search/types.hpp"

#include <cstdint>
#include <functional>
#include <queue>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace search {

struct RelaxedArc {
    StateIndex from;
    StateIndex to;
    std::uint64_t lower_cost;
};

// Допустима, если снимок содержит каждую разрешённую дугу с ценой не выше
// действительной. При расширении доступности снимок строится заново.
inline std::vector<std::uint64_t> relaxed_potential(
    StateIndex count, StateIndex goal, std::span<const RelaxedArc> arcs) {
    if (goal >= count) throw std::out_of_range("relaxed_potential: goal");
    using Item = std::pair<std::uint64_t, StateIndex>;
    std::vector<std::vector<Item>> incoming(count);
    for (const auto& arc : arcs) {
        if (arc.from >= count || arc.to >= count) throw std::out_of_range("relaxed_potential: arc");
        incoming[arc.to].emplace_back(arc.lower_cost, arc.from);
    }
    constexpr auto infinity = std::numeric_limits<std::uint64_t>::max();
    std::vector<std::uint64_t> result(count, infinity);
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pending;
    result[goal] = 0;
    pending.emplace(0, goal);
    while (!pending.empty()) {
        const auto [cost, node] = pending.top();
        pending.pop();
        if (cost != result[node]) continue;
        for (const auto& [weight, from] : incoming[node]) {
            if (weight >= infinity - cost || result[from] <= cost + weight) continue;
            result[from] = cost + weight;
            pending.emplace(result[from], from);
        }
    }
    for (auto& cost : result) if (cost == infinity) cost = 0;
    return result;
}

} // namespace search
