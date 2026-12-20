#include <sim/Simulation.hpp>
#include <sim/hierarchical_navigation.hpp>

#include <algorithm>
#include <cmath>

namespace sim {

RoutePreviewResult Simulation::preview_hierarchical_for_ship(std::uint32_t ship_id, std::uint32_t from,
    std::uint32_t to, HierarchicalNavigation& hierarchy, HierarchyResult* diagnostics,
    std::optional<travel::Resources> reserve) const {
    if (diagnostics) *diagnostics = {};
    const auto* ship = find_spacecraft(ship_id);
    const auto graph = live_navigation_for_ship(ship_id);
    const auto* source = graph.find_node_by_beacon(from);
    const auto* target = graph.find_node_by_beacon(to);
    if (!ship || !source || !target || from == to) return {false, "Некорректный запрос маршрута", {}};
    const auto profile = travel_profile(RouteCostMode::EarliestArrival);
    const auto available = reserve.value_or(travel::Resources{ship->fuel_mass, ship->warp_energy_j});
    const auto payable = [&](const Route& route) {
        auto stock = available;
        for (const auto& leg : route.legs) {
            const travel::Resources debit{std::ceil(leg.quote.metrics.use.fuel_kg),
                                         std::ceil(leg.quote.metrics.use.energy_j)};
            if (!travel::can_pay(stock,debit)) return false;
            stock.fuel_kg -= debit.fuel_kg;
            stock.energy_j -= debit.energy_j;
        }
        return true;
    };
    HierarchySnapshot snapshot;
    snapshot.revision = graph.revision();
    snapshot.context = ship_id;
    for (const auto& node : graph.nodes()) {
        const auto* cluster = find_star_system_for_beacon(node.beacon_id);
        if (!cluster) return {false, "Неизвестная система маяка", {}};
        snapshot.nodes.push_back({node.id, cluster->id});
    }
    for (const auto& edge : graph.edges()) {
        if (!route_edge_available(edge)) continue;
        const auto quote = travel::TravelModel::estimate(travel_link(edge), profile);
        if (!quote) continue;
        if (quote->metrics.duration > (std::uint64_t{1} << 53)) snapshot.single_label_safe = false;
        snapshot.edges.push_back({edge.id, edge.from_node_id, edge.to_node_id,
                                  static_cast<double>(quote->metrics.duration)});
    }
    auto path = hierarchy.find(snapshot, source->id, target->id);
    if (diagnostics) *diagnostics = path;
    if (path.status == HierarchyStatus::Found) {
        Route route;
        route.success = true;
        route.cost_mode = RouteCostMode::EarliestArrival;
        route.graph_revision = graph.revision();
        travel::Tick duration{};
        route.node_ids.push_back(source->id);
        route.beacon_ids.push_back(from);
        for (const auto id : path.edges) {
            const auto* edge = graph.find_edge(id);
            if (!edge || edge->from_node_id != route.node_ids.back()) {
                return {false, "Некорректное раскрытие портала", {}};
            }
            const auto quote = travel::TravelModel::estimate(travel_link(*edge), profile);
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
            return {true, {}, {std::move(route)}, search::SearchStatus::Found,
                    path.abstract_expanded + path.local_expanded};
        }
    } else if (path.status == HierarchyStatus::NoPath) {
        return {false, "Порталы недостижимы", {}, search::SearchStatus::CostLimitReached};
    }
    // Один минимум по времени не доказывает недостижимость при ограниченных ресурсах.
    auto alternatives = route_planner.find_routes(graph, source->id, target->id, RouteCostMode::EarliestArrival,
        3, available, [&](const RouteEdge& edge) { return route_edge_available(edge); });
    std::erase_if(alternatives, [&](const auto& option) { return !payable(option); });
    if (alternatives.empty()) return {false, "Не найден доступный маршрут с текущим запасом", {}};
    return {true, {}, std::move(alternatives), search::SearchStatus::Found};
}

}
