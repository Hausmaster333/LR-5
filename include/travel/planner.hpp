#pragma once

#include "graph/graph.hpp"
#include "search/algorithms.hpp"
#include "travel/model.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <set>
#include <utility>
#include <vector>

namespace travel {

using Network = graph::DirectedGraph<Link>;

struct Route {
    graph::VertexId from;
    graph::VertexId to;
    std::uint64_t revision{};
    std::vector<RouteLeg> legs;
    Tick duration{};
    Resources use;
    double cost{};
};

struct Plan {
    std::vector<Route> routes;
    search::YenStatus outcome{search::YenStatus::InvalidQuery};
    search::YenMetrics metrics{};
    std::size_t examined{}, resource_rejected{}, resource_edges_filtered{}, cost_rejected{};
};

inline Plan plan(const Network& net, graph::VertexId from, graph::VertexId to,
    const Profile& profile, Resources available, std::uint64_t revision, std::size_t candidates,
    search::SearchLimits limits = {}, bool conservative = false) {
    Plan result;
    if (!can_pay(available, {})) return result;
    std::set<std::uint32_t> filtered;
    bool link_overflow = false;
    const auto charge = [conservative](Resources use) {
        return conservative ? conservative_debit(use) : use;
    };
    auto paths = search::yen(net, from, to, candidates,
        [&](const Link& link) {
            const auto quote = TravelModel::estimate(link, profile);
            if (!quote && link.duration_overflow) link_overflow = true;
            return quote ? quote->cost : std::numeric_limits<double>::quiet_NaN();
        },
        [&](graph::EdgeId id) {
            const auto& link = net.edge(id);
            if (!link.open || !link.allowed) return false;
            const auto quote = TravelModel::estimate(link, profile);
            if (quote && !can_pay(available, charge(quote->metrics.use))) {
                filtered.insert(id.value);
                return false;
            }
            return true;
        }, limits);
    result.outcome = paths.status == search::YenStatus::InvalidCost && link_overflow
        ? search::YenStatus::CostLimitReached : paths.status;
    result.metrics = paths.metrics;
    result.resource_edges_filtered = filtered.size();
    for (const auto& path : paths.routes) {
        ++result.examined;
        Route route;
        route.from = from;
        route.to = to;
        route.revision = revision;
        route.cost = path.cost;
        auto current = from;
        auto remaining = available;
        bool feasible = can_pay(available, {});
        for (auto edge : path.path) {
            const auto quote = TravelModel::estimate(net.edge(edge), profile);
            if (!quote || route.duration > std::numeric_limits<Tick>::max() - quote->metrics.duration) {
                ++result.cost_rejected;
                feasible = false;
                break;
            }
            if (!debit(remaining, charge(quote->metrics.use))) {
                ++result.resource_rejected;
                feasible = false;
                break;
            }
            auto cursor = net.neighbors(current);
            std::optional<graph::VertexId> next;
            while (auto neighbor = cursor.next()) {
                if (neighbor->id == edge) {
                    next = neighbor->to;
                    break;
                }
            }
            if (!next) {
                feasible = false;
                break;
            }
            route.legs.push_back({edge, current, *next, *quote});
            current = *next;
            route.duration += quote->metrics.duration;
            route.use.fuel_kg += quote->metrics.use.fuel_kg;
            route.use.energy_j += quote->metrics.use.energy_j;
        }
        if (feasible && current == to) result.routes.push_back(std::move(route));
    }
    return result;
}

} // namespace travel
