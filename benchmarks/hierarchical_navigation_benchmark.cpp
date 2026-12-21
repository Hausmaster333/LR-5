#include <sim/navigation/hierarchical_navigation.hpp>

#include <algorithm>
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
using QueueItem = std::pair<unsigned, unsigned>;
using Adjacency = std::vector<std::vector<std::size_t>>;

struct Fixture {
    sim::HierarchySnapshot graph;
    Adjacency adjacent;
};

struct FlatResult {
    unsigned cost;
    unsigned expanded;
    std::vector<graph::EdgeId> path;
};

Adjacency prepare_flat(const sim::HierarchySnapshot& graph) {
    Adjacency result(graph.nodes.size());
    for (std::size_t i = 0; i < graph.edges.size(); ++i) result.at(graph.edges[i].from).push_back(i);
    return result;
}

FlatResult flat(const Fixture& fixture, unsigned start, unsigned target) {
    constexpr auto infinity = std::numeric_limits<unsigned>::max();
    constexpr auto no_edge = std::numeric_limits<std::size_t>::max();
    std::vector<unsigned> costs(fixture.adjacent.size(), infinity);
    std::vector<std::size_t> previous(fixture.adjacent.size(), no_edge);
    std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> pending;
    costs[start] = 0;
    pending.emplace(0, start);
    unsigned expanded = 0;
    while (!pending.empty()) {
        const auto [cost, node] = pending.top();
        pending.pop();
        if (cost != costs[node]) continue;
        ++expanded;
        if (node == target) break;
        for (auto position : fixture.adjacent[node]) {
            const auto& edge = fixture.graph.edges[position];
            const auto weight = static_cast<unsigned>(edge.cost);
            if (weight <= infinity - cost && cost + weight < costs[edge.to]) {
                costs[edge.to] = cost + weight;
                previous[edge.to] = position;
                pending.emplace(costs[edge.to], edge.to);
            }
        }
    }
    FlatResult result{costs[target], expanded, {}};
    if (result.cost == infinity) return result;
    for (auto cursor = target; cursor != start;) {
        const auto& edge = fixture.graph.edges.at(previous[cursor]);
        result.path.push_back(edge.edge);
        cursor = edge.from;
    }
    std::reverse(result.path.begin(), result.path.end());
    return result;
}

double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::micro>(Clock::now() - start).count();
}

bool valid_path(const sim::HierarchySnapshot& graph, unsigned from, unsigned to,
    const std::vector<graph::EdgeId>& path, unsigned cost) {
    unsigned current = from;
    unsigned total = 0;
    // EdgeId сохраняются после фильтрации, позиции вектора не обязаны совпадать.
    for (auto id : path) {
        const auto found = std::lower_bound(graph.edges.begin(), graph.edges.end(), id.value,
            [](const auto& edge, unsigned value) { return edge.edge.value < value; });
        if (found == graph.edges.end() || found->edge != id || found->from != current) return false;
        current = found->to;
        total += static_cast<unsigned>(found->cost);
    }
    return current == to && total == cost;
}

Fixture make_fixture(unsigned count, bool extra_beacons) {
    Fixture result;
    auto& graph = result.graph;
    for (unsigned node = 0; node < count; ++node) graph.nodes.push_back({node, node / 100});
    const auto add = [&](unsigned from, unsigned to, unsigned cost) {
        graph.edges.push_back({{static_cast<unsigned>(graph.edges.size())}, from, to, double(cost)});
    };
    for (unsigned node = 1; node < count; ++node) {
        add(node - 1, node, 2);
        add(node, node - 1, 3);
        if (node >= 5 && (node - 5) / 100 == node / 100) add(node - 5, node, 8);
        if (extra_beacons && node % 100 != 0) {
            add(node - 1, node, 7); // параллельная, доступная, но более дорогая дуга
            const auto origin = node / 100 * 100;
            if (origin < node - 1) add(origin, node, node - origin + 2);
        }
    }
    return result;
}

void measurement(unsigned count, unsigned repeat, bool extra_beacons, bool nearby) {
    const auto started = Clock::now();
    auto fixture = make_fixture(count, extra_beacons);
    const auto snapshot_us = elapsed(started);
    const auto start = nearby ? 10U : 0U;
    const auto target = nearby ? 89U : count - 1;
    auto stamp = Clock::now();
    fixture.adjacent = prepare_flat(fixture.graph);
    const auto flat_prepare_us = elapsed(stamp);
    stamp = Clock::now();
    const auto baseline = flat(fixture, start, target);
    const auto flat_us = elapsed(stamp);
    sim::HierarchicalNavigation hierarchy;
    stamp = Clock::now();
    const auto cold = hierarchy.find(fixture.graph, start, target);
    const auto cold_us = elapsed(stamp);
    stamp = Clock::now();
    const auto warm = hierarchy.find(fixture.graph, start, target);
    const auto warm_us = elapsed(stamp);

    // Адресный отказ другого борта на первой использованной дуге.
    ++fixture.graph.context;
    ++fixture.graph.revision;
    const auto removed = baseline.path.front();
    std::erase_if(fixture.graph.edges, [&](const auto& edge) { return edge.edge == removed; });
    fixture.adjacent = prepare_flat(fixture.graph);
    const auto after = flat(fixture, start, target);
    stamp = Clock::now();
    const auto revised = hierarchy.find(fixture.graph, start, target);
    const auto revised_us = elapsed(stamp);
    if (after.path.empty() || revised.status != sim::HierarchyStatus::Found ||
        revised.cost != after.cost || !valid_path(fixture.graph, start, target, revised.edges, after.cost) ||
        !valid_path(fixture.graph, start, target, after.path, after.cost)) {
        throw std::runtime_error("changed access path differs from flat");
    }
    if (cold.status != sim::HierarchyStatus::Found || cold.cost != baseline.cost ||
        warm.edges != cold.edges || !warm.snapshot_reused || revised.snapshot_reused) {
        throw std::runtime_error("hierarchy benchmark differs from flat");
    }
    // Для исходного пути проверяем конкретные рёбра в полном legal view.
    const auto original = make_fixture(count, extra_beacons);
    if (!valid_path(original.graph, start, target, cold.edges, baseline.cost) ||
        !valid_path(original.graph, start, target, baseline.path, baseline.cost)) {
        throw std::runtime_error("original benchmark path invalid");
    }
    std::cout << count << ',' << repeat << ',' << (extra_beacons ? "beacons" : "chain") << ','
              << (nearby ? "local" : "far") << ',' << fixture.graph.edges.size() + 1 << ','
              << snapshot_us << ',' << flat_prepare_us << ',' << flat_us << ',' << cold_us << ','
              << warm_us << ',' << revised_us << ',' << baseline.expanded << ',' << cold.abstract_expanded
              << ',' << cold.local_expanded << ',' << warm.local_expanded << ',' << cold.portal_count
              << ',' << cold.cached_sources << ',' << cold.cost << ',' << revised.cost << '\n';
}

} // namespace

int main() {
    std::cout << "vertices,repeat,topology,query,edges,snapshot_us,flat_prepare_us,flat_us,cold_us,warm_us,"
                 "invalidation_us,flat_expanded,abstract_expanded,cold_local_expanded,warm_local_expanded,"
                 "portals,cached_sources,cost,revised_cost\n";
    for (auto count : {100U, 1000U, 10000U, 100000U}) {
        for (unsigned repeat = 0; repeat <= 5; ++repeat) {
            measurement(count, repeat, false, false);
            if (count != 100000) {
                measurement(count, repeat, true, false);
                measurement(count, repeat, true, true);
            }
        }
    }
}
