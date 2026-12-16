#pragma once

#include "graph/graph.hpp"
#include "search/algorithms.hpp"
#include "travel/model.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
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
};

inline Plan plan(const Network& net, graph::VertexId from, graph::VertexId to,
    const Profile& profile, Resources available, std::uint64_t revision, std::size_t candidates,
    search::SearchLimits limits = {}) {
    auto paths = search::yen(net, from, to, candidates,
        [&](const Link& link) {
            return TravelModel::estimate(link, profile).value().cost;
        },
        [&](graph::EdgeId id) {
            return TravelModel::estimate(net.edge(id), profile).has_value();
        }, limits);
    Plan result;
    result.outcome = paths.status;
    result.metrics = paths.metrics;
    for (const auto& path : paths.routes) {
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
            if (!quote || !can_pay(remaining, quote->metrics.use)
                || route.duration > std::numeric_limits<Tick>::max() - quote->metrics.duration) {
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
            remaining.fuel_kg -= quote->metrics.use.fuel_kg;
            remaining.energy_j -= quote->metrics.use.energy_j;
        }
        if (feasible && current == to) result.routes.push_back(std::move(route));
    }
    return result;
}

} // namespace travel
