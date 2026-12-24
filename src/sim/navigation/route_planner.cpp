#include "sim/navigation/route_planner.hpp"
#include "travel/planner.hpp"

#include <algorithm>
#include <limits>
#include <unordered_map>
#include <stdexcept>
#include <utility>

namespace sim {
namespace {

// Сохраняет ID исходной сети. Оценка и политика вычисляются один раз для
// каждого просмотренного ребра, включая повторные проходы алгоритма Йена.
struct RouteNetwork {
    using EdgeDataType = travel::Link;
    const RouteGraph& source;
    const std::function<bool(const RouteEdge&)>& allow;
    mutable std::unordered_map<std::uint32_t, travel::Link> links;

    std::size_t vertex_count() const { return source.nodes().size(); }

    graph::VertexIndex index_of(graph::VertexId id) const {
        const auto* node = source.find_node(id.value);
        if (!node) throw std::out_of_range("unknown route node");
        return static_cast<graph::VertexIndex>(node - source.nodes().data());
    }

    graph::Endpoints endpoints(graph::EdgeId id) const {
        const auto& original = *source.find_edge(id);
        return {{original.from_node_id}, {original.to_node_id}};
    }

    const travel::Link& edge(graph::EdgeId id) const {
        if (const auto found = links.find(id.value); found != links.end()) return found->second;
        const auto& original = *source.find_edge(id);
        auto link = travel_link(original);
        link.open = link.open && (!allow || allow(original));
        return links.emplace(id.value, link).first->second;
    }

    struct Cursor {
        const RouteNetwork& network;
        std::span<const graph::EdgeId> remaining;

        std::optional<graph::Neighbor<travel::Link, graph::VertexIndex>> next() {
            if (remaining.empty()) return {};
            const auto id = remaining.front();
            remaining = remaining.subspan(1);
            return graph::Neighbor<travel::Link, graph::VertexIndex>{
                id, network.index_of(network.endpoints(id).to), network.edge(id)};
        }
    };

    Cursor neighbors_at(graph::VertexIndex index) const {
        return {*this, source.outgoing_edges(source.nodes().at(index).id)};
    }
};

} // namespace

Route RoutePlanner::find_route(
    const RouteGraph& graph,
    std::uint32_t start_node_id,
    std::uint32_t target_node_id
) const {
    std::vector<Route> routes = find_routes(
        graph,
        start_node_id,
        target_node_id,
        RouteCostMode::Balanced,
        1
    );

    if (!routes.empty()) {
        return routes.front();
    }

    Route result;
    result.error = graph.find_node(start_node_id) && graph.find_node(target_node_id)
        ? "Маршрут не найден"
        : "Узел маршрута не найден";
    return result;
}

std::vector<Route> RoutePlanner::find_routes(
    const RouteGraph& graph,
    std::uint32_t start_node_id,
    std::uint32_t target_node_id,
    RouteCostMode mode,
    std::size_t maximum_routes,
    travel::Resources available,
    const std::function<bool(const RouteEdge&)>& allow_edge,
    search::SearchLimits limits,
    RouteSearchDiagnostics* diagnostics,
    bool conservative
) const {
    if (diagnostics) {
        *diagnostics = {};
        diagnostics->status = search::SearchStatus::InvalidQuery;
    }
    if (maximum_routes == 0) {
        if (diagnostics) diagnostics->coverage = RouteCoverage::SampleLimit;
        return {};
    }
    if (!graph.find_node(start_node_id) || !graph.find_node(target_node_id)) return {};
    const RouteNetwork network{graph, allow_edge, {}};
    const auto result = travel::plan(network, {start_node_id}, {target_node_id},
        travel_profile(mode), available, graph.revision(), maximum_routes, limits, conservative);
    if (diagnostics) {
        auto& d = *diagnostics;
        d.status.reset();
        d.outcome = result.outcome;
        d.expanded = result.metrics.expanded;
        d.examined = result.examined;
        d.resource_rejected = result.resource_rejected;
        d.resource_edges_filtered = result.resource_edges_filtered;
        if (result.routes.empty() && (d.resource_rejected || d.resource_edges_filtered))
            d.refusal = RouteRefusal::ResourceLimited;
        switch (result.outcome) {
            case search::YenStatus::Complete:
                d.coverage = RouteCoverage::SampleLimit;
                if (!result.routes.empty()) d.status = search::SearchStatus::Found;
                break;
            case search::YenStatus::Exhausted:
                d.coverage = RouteCoverage::Exhausted;
                if (!result.routes.empty()) d.status = search::SearchStatus::Found;
                else if (result.cost_rejected) d.status = search::SearchStatus::CostLimitReached;
                else if (d.refusal == RouteRefusal::None) d.status = search::SearchStatus::NoPath;
                break;
            case search::YenStatus::BudgetExceeded:
                d.coverage = RouteCoverage::BudgetLimit;
                d.status = search::SearchStatus::BudgetExceeded;
                break;
            case search::YenStatus::CostLimitReached:
                d.coverage = RouteCoverage::Interrupted;
                d.status = search::SearchStatus::CostLimitReached;
                break;
            case search::YenStatus::InvalidQuery:
                d.status = search::SearchStatus::InvalidQuery;
                break;
            case search::YenStatus::InvalidCost:
                d.coverage = RouteCoverage::Interrupted;
                d.status = search::SearchStatus::InvalidCost;
                break;
        }
        if (result.cost_rejected && !d.status) d.status = search::SearchStatus::CostLimitReached;
        if (d.refusal != RouteRefusal::None && d.coverage == RouteCoverage::Exhausted &&
            d.resource_edges_filtered) d.coverage = RouteCoverage::Interrupted;
    }
    std::vector<Route> routes;
    for (const auto& option : result.routes) {
        if (routes.size() >= maximum_routes) break;
        Route route;
        route.success = true;
        route.cost_mode = mode;
        route.graph_revision = option.revision;
        route.total_cost = option.cost;
        route.total_estimated_time = static_cast<double>(option.duration) / travel::ticks_per_second;
        route.node_ids.push_back(start_node_id);
        route.beacon_ids.push_back(graph.find_node(start_node_id)->beacon_id);
        for (const auto& leg : option.legs) {
            const auto& original = *graph.find_edge(leg.edge);
            route.legs.push_back({original.id, {original.from_node_id}, {original.to_node_id}, leg.quote});
            route.node_ids.push_back(original.to_node_id);
            route.beacon_ids.push_back(graph.find_node(original.to_node_id)->beacon_id);
            route.total_risk += leg.quote.metrics.hazard;
        }
        routes.push_back(std::move(route));
    }
    return routes;
}

const char* route_search_error(const RouteSearchDiagnostics& search) {
    if (search.status == search::SearchStatus::BudgetExceeded) return "Исчерпан бюджет поиска";
    if (search.status == search::SearchStatus::InvalidQuery) return "Некорректный запрос маршрута";
    if (search.status == search::SearchStatus::InvalidCost) return "Некорректная стоимость перехода";
    if (search.status == search::SearchStatus::CostLimitReached) return "Превышен предел стоимости маршрута";
    if (search.refusal == RouteRefusal::ResourceLimited) return "Не хватает ресурсов среди проверенных вариантов";
    if (search.status == search::SearchStatus::NoPath) return "В этом снимке навигации пути нет";
    if (search.coverage == RouteCoverage::SampleLimit) return "Достигнут предел выборки маршрутов";
    return "Проверка маршрута не завершена";
}

} // namespace sim
