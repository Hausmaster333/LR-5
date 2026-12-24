#include <sim/simulation.hpp>
#include <sim/navigation/hierarchical_navigation.hpp>

#include <algorithm>
#include <cmath>

namespace sim {

RoutePreviewResult Simulation::preview_hierarchical_for_ship(std::uint32_t ship_id, std::uint32_t from,
    std::uint32_t to, HierarchicalNavigation& hierarchy, HierarchyResult* diagnostics,
    std::optional<travel::Resources> reserve) const {
    if (diagnostics) *diagnostics = {};
    const auto* ship = find_spacecraft(ship_id);
    const auto view = live_navigation_for_ship(ship_id);
    const auto& graph = view.network;
    const auto* source = graph.find_node_by_beacon(from);
    const auto* target = graph.find_node_by_beacon(to);
    RouteSearchDiagnostics info;
    if (!ship || !source || !target || from == to) {
        info.status = search::SearchStatus::InvalidQuery;
        return {false, route_search_error(info), {}, info.status, 0, info};
    }
    const auto profile = travel_profile(RouteCostMode::EarliestArrival);
    const auto available = reserve.value_or(travel::Resources{ship->fuel_mass, ship->warp_energy_j});
    const auto payable = [&](const Route& route) {
        auto stock = available;
        for (const auto& leg : route.legs) {
            if (!travel::debit(stock, travel::conservative_debit(leg.quote.metrics.use))) return false;
        }
        return true;
    };
    HierarchySnapshot snapshot;
    snapshot.revision = graph.revision();
    snapshot.context = ship_id;
    snapshot.nodes.reserve(graph.nodes().size());
    snapshot.edges.reserve(graph.edges().size());
    // Оценки живут один запрос. Повторный обход ECS при раскрытии пути не нужен.
    std::vector<std::optional<travel::Quote>> quotes;
    quotes.reserve(graph.edges().size());
    for (const auto& node : graph.nodes()) {
        const auto* cluster = find_star_system_for_beacon(node.beacon_id);
        if (!cluster) return {false, "Неизвестная система маяка", {}};
        snapshot.nodes.push_back({node.id, cluster->id});
    }
    for (const auto& edge : graph.edges()) {
        auto& quote = quotes.emplace_back();
        if (!route_beacons_available(edge)) continue;
        const auto link = *view.link(edge);
        if (!link.open || !link.allowed) continue;
        quote = travel::TravelModel::estimate(link, profile);
        if (!quote) {
            snapshot.single_label_safe = false;
            continue;
        }
        if (quote->metrics.duration > (std::uint64_t{1} << 53)) snapshot.single_label_safe = false;
        snapshot.edges.push_back({edge.id, edge.from_node_id, edge.to_node_id,
                                  static_cast<double>(quote->metrics.duration)});
    }
    auto path = hierarchy.find(snapshot, source->id, target->id);
    if (diagnostics) *diagnostics = path;
    const auto hierarchy_work = path.abstract_expanded + path.local_expanded;
    info.expanded = hierarchy_work;
    if (path.status == HierarchyStatus::Found) {
        Route route;
        route.success = true;
        route.cost_mode = RouteCostMode::EarliestArrival;
        route.graph_revision = graph.revision();
        travel::Tick duration{};
        route.node_ids.reserve(path.edges.size() + 1);
        route.beacon_ids.reserve(path.edges.size() + 1);
        route.legs.reserve(path.edges.size());
        route.node_ids.push_back(source->id);
        route.beacon_ids.push_back(from);
        for (const auto id : path.edges) {
            const auto* edge = graph.find_edge(id);
            if (!edge || edge->from_node_id != route.node_ids.back()) {
                return {false, "Некорректное раскрытие портала", {}};
            }
            const auto& quote = quotes[edge - graph.edges().data()];
            if (!quote) return {false, "Портал недоступен", {}};
            const auto* next = graph.find_node(edge->to_node_id);
            if (!next) return {false, "Портал не привязан к узлу", {}};
            route.legs.push_back({id, {edge->from_node_id}, {edge->to_node_id}, *quote});
            route.node_ids.push_back(edge->to_node_id);
            route.beacon_ids.push_back(next->beacon_id);
            route.total_cost += quote->cost;
            route.total_risk += quote->metrics.hazard;
            duration += quote->metrics.duration;
        }
        route.total_estimated_time = static_cast<double>(duration) / travel::ticks_per_second;
        if (route.beacon_ids.back() == to && payable(route)) {
            info.status = search::SearchStatus::Found;
            info.coverage = RouteCoverage::SampleLimit;
            info.examined = 1;
            return {true, {}, {std::move(route)}, info.status, info.expanded, info};
        }
    } else if (path.status == HierarchyStatus::NoPath) {
        info.status = search::SearchStatus::NoPath;
        info.coverage = RouteCoverage::Exhausted;
        return {false, route_search_error(info), {}, info.status, info.expanded, info};
    }
    // Один минимум по времени не доказывает недостижимость при ограниченных ресурсах.
    RouteSearchDiagnostics fallback;
    auto alternatives = route_planner.find_routes(view, source->id, target->id, RouteCostMode::EarliestArrival,
        3, available, [&](const RouteEdge& edge) { return route_beacons_available(edge); }, {}, &fallback, true);
    fallback.hierarchy_refusal = path.status == HierarchyStatus::Found
        ? RouteRefusal::HierarchyUnpayable : RouteRefusal::HierarchyInapplicable;
    fallback.expanded += hierarchy_work;
    if (path.status == HierarchyStatus::Found) {
        ++fallback.examined;
        ++fallback.resource_rejected;
    }
    const auto rejected = std::erase_if(alternatives, [&](const auto& option) { return !payable(option); });
    fallback.resource_rejected += rejected;
    if (alternatives.empty() && (rejected || path.status == HierarchyStatus::Found)) {
        fallback.refusal = RouteRefusal::ResourceLimited;
        if (fallback.status == search::SearchStatus::Found || fallback.status == search::SearchStatus::NoPath)
            fallback.status.reset();
    }
    if (alternatives.empty())
        return {false, route_search_error(fallback), {}, fallback.status, fallback.expanded, fallback};
    return {true, {}, std::move(alternatives), fallback.status, fallback.expanded, fallback};
}

}
