#include <sim/navigation/hierarchical_navigation.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <queue>
#include <set>
#include <utility>

namespace sim {

struct HierarchicalNavigation::Index {
    using Position = std::size_t;
    using Cost = std::uint64_t;
    using Entry = std::pair<Cost, Position>;
    using Queue = std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>>;
    static constexpr auto unreachable = std::numeric_limits<Cost>::max();

    struct Arc {
        Position from;
        Position to;
        graph::EdgeId id;
        Cost cost;
    };
    struct Label {
        Cost cost{};
        std::optional<Position> predecessor;
    };
    using Row = std::map<Position, Label>;

    HierarchySnapshot snapshot;
    bool valid{};
    std::map<std::uint32_t, Position> positions;
    std::vector<std::vector<Position>> adjacency;
    std::vector<Arc> arcs;
    std::vector<bool> portals;
    std::map<std::uint32_t, std::vector<Position>> cluster_portals;
    std::map<Position, Row> rows;

    explicit Index(const HierarchySnapshot& input)
        : snapshot(input), adjacency(input.nodes.size()), portals(input.nodes.size()) {
        if (!input.single_label_safe) return;
        for (Position i = 0; i < input.nodes.size(); ++i) {
            if (!positions.emplace(input.nodes[i].node, i).second) return;
        }
        // Точные целые стоимости устраняют зависимость суммы от группировки участков.
        constexpr auto exact_limit = Cost{1} << 53;
        Cost total = 0;
        std::set<std::uint32_t> ids;
        for (const auto& edge : input.edges) {
            const auto from = positions.find(edge.from);
            const auto to = positions.find(edge.to);
            if (from == positions.end() || to == positions.end() || !ids.insert(edge.edge.value).second ||
                !std::isfinite(edge.cost) || edge.cost < 0 ||
                edge.cost > static_cast<double>(exact_limit) || std::trunc(edge.cost) != edge.cost) return;
            const auto cost = static_cast<Cost>(edge.cost);
            if (cost > exact_limit - total) return;
            total += cost;
            adjacency[from->second].push_back(arcs.size());
            arcs.push_back({from->second, to->second, edge.edge, cost});
            if (cluster(from->second) != cluster(to->second)) {
                portals[from->second] = true;
                portals[to->second] = true;
            }
        }
        for (Position i = 0; i < portals.size(); ++i) {
            if (portals[i]) cluster_portals[cluster(i)].push_back(i);
        }
        valid = true;
    }

    std::uint32_t cluster(Position position) const { return snapshot.nodes[position].cluster; }

    Row local_search(Position start, std::size_t& expanded) const {
        Row labels{{start, {0, std::nullopt}}};
        Queue queue;
        queue.emplace(0, start);
        while (!queue.empty()) {
            const auto [cost, source] = queue.top();
            queue.pop();
            if (cost != labels.at(source).cost) continue;
            ++expanded;
            for (const auto edge : adjacency[source]) {
                const auto& arc = arcs[edge];
                if (cluster(arc.to) != cluster(start)) continue;
                const auto candidate = cost + arc.cost;
                const auto prior = labels.find(arc.to);
                if (prior != labels.end() && prior->second.cost <= candidate) continue;
                labels.insert_or_assign(arc.to, Label{candidate, edge});
                queue.emplace(candidate, arc.to);
            }
        }
        return labels;
    }
};

HierarchicalNavigation::HierarchicalNavigation() = default;
HierarchicalNavigation::~HierarchicalNavigation() = default;
HierarchicalNavigation::HierarchicalNavigation(HierarchicalNavigation&&) noexcept = default;
HierarchicalNavigation& HierarchicalNavigation::operator=(HierarchicalNavigation&&) noexcept = default;

void HierarchicalNavigation::clear() noexcept { index.reset(); }

HierarchyResult HierarchicalNavigation::find(const HierarchySnapshot& snapshot, std::uint32_t start,
                                              std::uint32_t target) {
    HierarchyResult result;
    result.snapshot_reused = index && index->snapshot == snapshot;
    if (!result.snapshot_reused) index = std::make_unique<Index>(snapshot);
    if (!index->valid || !index->positions.contains(start) || !index->positions.contains(target)) return result;

    using Position = Index::Position;
    using Cost = Index::Cost;
    struct Parent {
        Position source{};
        std::optional<Position> external;
    };
    const auto source = index->positions.at(start);
    const auto goal = index->positions.at(target);
    result.portal_count = std::count(index->portals.begin(), index->portals.end(), true);
    std::optional<Index::Row> temporary;
    const auto row = [&](Position position) -> const Index::Row& {
        if (!index->portals[position]) {
            if (!temporary) temporary = index->local_search(source, result.local_expanded);
            return *temporary;
        }
        const auto found = index->rows.find(position);
        if (found != index->rows.end()) return found->second;
        return index->rows.emplace(position, index->local_search(position, result.local_expanded)).first->second;
    };

    std::vector<Cost> labels(snapshot.nodes.size(), Index::unreachable);
    std::vector<Parent> parents(snapshot.nodes.size());
    Index::Queue queue;
    labels[source] = 0;
    queue.emplace(0, source);
    while (!queue.empty()) {
        const auto [cost, position] = queue.top();
        queue.pop();
        if (labels[position] != cost) continue;
        ++result.abstract_expanded;
        if (position == goal) break;
        const auto relax = [&](Position next, Cost weight, std::optional<Position> external) {
            if (const auto candidate = cost + weight; candidate < labels[next]) {
                labels[next] = candidate;
                parents[next] = {position, external};
                queue.emplace(candidate, next);
            }
        };

        const auto& local = row(position);
        const auto connect = [&](Position next) {
            if (const auto found = local.find(next); found != local.end()) {
                relax(next, found->second.cost, std::nullopt);
            }
        };
        const auto group = index->cluster(position);
        if (const auto siblings = index->cluster_portals.find(group); siblings != index->cluster_portals.end()) {
            for (const auto portal : siblings->second) connect(portal);
        }
        if (group == index->cluster(goal) && !index->portals[goal]) connect(goal);
        for (const auto edge : index->adjacency[position]) {
            const auto& arc = index->arcs[edge];
            if (index->cluster(arc.to) != group) relax(arc.to, arc.cost, edge);
        }
    }

    result.cached_sources = index->rows.size();
    if (labels[goal] == Index::unreachable) {
        result.status = HierarchyStatus::NoPath;
        return result;
    }
    result.status = HierarchyStatus::Found;
    result.cost = static_cast<double>(labels[goal]);
    for (auto vertex = goal; vertex != source;) {
        const auto [previous, external] = parents[vertex];
        if (external) {
            result.edges.push_back(index->arcs[*external].id);
        } else {
            const auto& local = row(previous);
            while (vertex != previous) {
                const auto& arc = index->arcs[*local.at(vertex).predecessor];
                result.edges.push_back(arc.id);
                vertex = arc.from;
            }
        }
        vertex = previous;
    }
    std::reverse(result.edges.begin(), result.edges.end());
    return result;
}

} // namespace sim
