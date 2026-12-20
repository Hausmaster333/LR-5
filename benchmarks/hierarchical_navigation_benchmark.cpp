#include <sim/hierarchical_navigation.hpp>

#include <chrono>
#include <functional>
#include <iostream>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using Arc = std::pair<unsigned, unsigned>;
using Adjacency = std::vector<std::vector<Arc>>;

struct FlatResult {
    unsigned cost;
    unsigned expanded;
};

FlatResult flat(const Adjacency& graph, unsigned target) {
    constexpr auto infinity = std::numeric_limits<unsigned>::max();
    std::vector<unsigned> costs(graph.size(), infinity);
    std::priority_queue<Arc, std::vector<Arc>, std::greater<Arc>> pending;
    costs[0] = 0;
    pending.emplace(0, 0);
    unsigned expanded = 0;
    while (!pending.empty()) {
        const auto [cost, node] = pending.top();
        pending.pop();
        if (cost != costs[node]) continue;
        ++expanded;
        if (node == target) return {cost, expanded};
        for (const auto& [next, weight] : graph[node]) {
            if (cost + weight < costs[next]) {
                costs[next] = cost + weight;
                pending.emplace(costs[next], next);
            }
        }
    }
    return {infinity, expanded};
}

double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::micro>(Clock::now() - start).count();
}

} // namespace

int main() {
    std::cout << "vertices,edges,flat_us,cold_us,warm_us,invalidation_us,flat_expanded,"
                 "abstract_expanded,cold_local_expanded,warm_local_expanded,portals,cached_sources,cost\n";
    for (const auto count : {100U, 1000U, 10000U, 100000U}) {
        sim::HierarchySnapshot graph;
        Adjacency adjacency(count);
        for (unsigned node = 0; node < count; ++node) graph.nodes.push_back({node, node / 100});
        const auto add = [&](unsigned from, unsigned to, unsigned cost) {
            graph.edges.push_back({{static_cast<unsigned>(graph.edges.size())}, from, to, static_cast<double>(cost)});
            adjacency[from].emplace_back(to, cost);
        };
        for (unsigned node = 1; node < count; ++node) {
            add(node - 1, node, 2);
            add(node, node - 1, 3);
            if (node >= 5 && (node - 5) / 100 == node / 100) add(node - 5, node, 8);
        }
        auto t = Clock::now();
        const auto baseline = flat(adjacency, count - 1);
        const auto flat_us = elapsed(t);
        sim::HierarchicalNavigation hierarchy;
        t = Clock::now();
        const auto cold = hierarchy.find(graph, 0, count - 1);
        const auto cold_us = elapsed(t);
        t = Clock::now();
        const auto warm = hierarchy.find(graph, 0, count - 1);
        const auto warm_us = elapsed(t);
        ++graph.revision;
        t = Clock::now();
        const auto invalidated = hierarchy.find(graph, 0, count - 1);
        const auto invalidation_us = elapsed(t);
        if (cold.status != sim::HierarchyStatus::Found || cold.cost != baseline.cost ||
            warm.edges != cold.edges || invalidated.edges != cold.edges ||
            !warm.snapshot_reused || invalidated.snapshot_reused) {
            throw std::runtime_error("hierarchy benchmark result differs from the reference");
        }
        std::cout << count << ',' << graph.edges.size() << ',' << flat_us << ',' << cold_us << ',' << warm_us
                  << ',' << invalidation_us << ',' << baseline.expanded << ',' << cold.abstract_expanded
                  << ',' << cold.local_expanded << ',' << warm.local_expanded << ',' << cold.portal_count
                  << ',' << cold.cached_sources << ',' << cold.cost << '\n';
    }
}
