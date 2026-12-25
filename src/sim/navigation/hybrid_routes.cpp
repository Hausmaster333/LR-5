#include "sim/simulation.hpp"
#include "worldgen/hybrid_search.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace sim {

std::optional<worldgen::FreeWarpLeg> Simulation::free_warp_quote(
    const FlightRead& ship, std::uint32_t from_id, std::uint32_t to_id, worldgen::FreeWarpProfile profile,
    std::optional<travel::Resources> available) const {
    const auto* from = find_beacon(from_id);
    const auto* to = find_beacon(to_id);
    const auto* source_system = find_star_system_for_beacon(from_id);
    const auto* target_system = find_star_system_for_beacon(to_id);
    const auto* galaxy = map_galaxy_for_beacon(from_id);
    if (!ship.warp_available() || !from || !to || !source_system || !target_system || !galaxy || from_id == to_id
        || galaxy != map_galaxy_for_beacon(to_id) || ship.current_system_id != source_system->id
        || (ship.body.position - from->body.position).length() > from->activation_radius) return std::nullopt;
    const bool local = source_system->id == target_system->id;
    if (!local && (from->type != NavigationBeaconType::Interstellar
        || to->type != NavigationBeaconType::Interstellar)) return std::nullopt;
    if (regional_weather(source_system->id, target_system->id, ship.id).blocked) return std::nullopt;
    const auto region = local ? source_system->id : galaxy->id;
    const auto level = local ? worldgen::WarpScale::Local : worldgen::WarpScale::Interstellar;
    constexpr double meters_per_local_unit = 1.0e6;
    const auto position = [&](const WorldSystem& system, const BeaconRead& beacon) {
        const auto p = local ? beacon.body.position / meters_per_local_unit : system.interstellar_position_ly;
        return worldgen::WarpPoint{{beacon.id, {p.x, p.y}}, region};
    };
    return worldgen::quote_warp(level, position(*source_system, *from), position(*target_system, *to),
        profile, available.value_or(travel::Resources{ship.fuel_mass, ship.warp_energy_j}));
}

RoutePreviewResult Simulation::preview_free_warp(std::uint32_t target, worldgen::FreeWarpProfile profile) const {
    if (!active_spacecraft_id) return {false, "Нет активного корабля", {}};
    const auto& ship = active_spacecraft();
    const auto* start = find_nearest_beacon(ship.body.position, std::numeric_limits<double>::infinity());
    if (!ship.warp_available() || !ship.alive() || ship.docked() || ship.warp_drive.active() || !start)
        return {false, "Свободный варп сейчас недоступен", {}};
    const auto selected = free_warp_quote(ship, start->id, target, profile);
    const auto* start_node = route_node_for_beacon(start->id);
    const auto* target_node = route_node_for_beacon(target);
    if (!selected || !start_node || !target_node) return {false, "Нет допустимого свободного перехода", {}};
    Route route;
    route.success = true;
    route.node_ids = {start_node->id, target_node->id};
    route.beacon_ids = {start->id, target};
    route.legs.push_back({{std::numeric_limits<std::uint32_t>::max()}, {start_node->id}, {target_node->id}, selected->quote});
    route.total_estimated_time = static_cast<double>(selected->quote.metrics.duration) / travel::ticks_per_second;
    route.total_cost = selected->quote.cost;
    route.graph_revision = route_graph().revision();
    route.implicit_legs.push_back(selected);
    route.hybrid_profile = worldgen::HybridProfile{profile, profile};
    return {true, {}, {std::move(route)}};
}

RoutePreviewResult Simulation::preview_hybrid_warp(std::uint32_t target, worldgen::HybridProfile profile) const {
    if (!active_spacecraft_id) return {false, "Нет активного корабля", {}};
    const auto& ship = active_spacecraft();
    const auto* from = find_nearest_beacon(ship.body.position, std::numeric_limits<double>::infinity());
    if (!ship.warp_available() || !ship.alive() || ship.docked() || ship.warp_drive.active() || !from)
        return {false, "Смешанный маршрут сейчас недоступен", {}};
    if ((from->body.position - ship.body.position).length() > from->activation_radius)
        return {false, "Корабль вне зоны стартового маяка", {}};
    return plan_hybrid_warp(ship, from->id, target, profile);
}

RoutePreviewResult Simulation::preview_known_hybrid_for_ship(
    std::uint32_t ship_id, std::uint32_t from, std::uint32_t to,
    const NavigationView& known, travel::Resources resources,
    worldgen::HybridProfile profile, search::SearchLimits limits
) const {
    const auto* ship = find_spacecraft(ship_id);
    if (!ship) return {false, "Корабль не найден", {}, search::SearchStatus::InvalidQuery};
    return plan_hybrid_warp(*ship, from, to, profile, &known, resources, limits);
}

RoutePreviewResult Simulation::plan_hybrid_warp(const FlightRead& ship, std::uint32_t from,
    std::uint32_t to, worldgen::HybridProfile profile, const NavigationView* knowledge,
    std::optional<travel::Resources> available, search::SearchLimits limits) const {
    if (!ship.warp_available()) return {false, "Варп-привод недоступен", {}, search::SearchStatus::InvalidQuery};
    const auto live = live_navigation_for_ship(ship.id);
    const auto& view = knowledge ? *knowledge : live;
    const auto& graph = view.network;
    constexpr double local_unit = 1.0e6;
    std::vector<worldgen::WarpNode> nodes;
    for (const auto& galaxy : atlas()) {
        for (const auto& system : galaxy.star_systems) {
            for (const auto& beacon : system.navigation_beacons) {
                if (knowledge ? !view.find_node_by_beacon(beacon.id) : !beacon.jump_available) continue;
                // Внутрисистемная цена зависит от текущего положения маяка.
                const auto& position = find_beacon(beacon.id)->body.position;
                nodes.push_back({beacon.id, system.id, galaxy.id,
                    {position.x / local_unit, position.y / local_unit},
                    {system.interstellar_position_ly.x, system.interstellar_position_ly.y},
                    beacon.type == NavigationBeaconType::Interstellar});
            }
        }
    }
    RouteSearchDiagnostics info;
    worldgen::HybridNetwork network(std::move(nodes), {},
        [&](std::uint32_t system, double radius) {
            auto nearby = nearby_systems(system, radius);
            std::erase_if(nearby, [&](auto target) {
                if (knowledge) return view.free_passage && !view.free_passage(system, target);
                return regional_weather(system, target, ship.id).blocked;
            });
            return nearby;
        });
    for (const auto& edge : graph.edges()) {
        const auto candidate = view.link(edge);
        if (!candidate) continue;
        const auto& link = *candidate;
        if (!link.open || !link.allowed || (!knowledge && !route_beacons_available(edge))) continue;
        const auto quote = travel::TravelModel::estimate(link, travel_profile(RouteCostMode::Balanced));
        if (!quote) {
            info.status = link.duration_overflow ? search::SearchStatus::CostLimitReached : search::SearchStatus::InvalidCost;
            return {false, route_search_error(info), {}, info.status, 0, info};
        }
        network.add_leg({graph.find_node(edge.from_node_id)->beacon_id,
            graph.find_node(edge.to_node_id)->beacon_id, edge.id, {}, *quote});
    }
    auto remaining = available.value_or(travel::Resources{ship.fuel_mass, ship.warp_energy_j});
    if (!travel::can_pay(remaining, {})) {
        info.status = search::SearchStatus::InvalidQuery;
        return {false, route_search_error(info), {}, info.status, 0, info};
    }
    const auto valid_profile = [](const worldgen::FreeWarpProfile& caps) {
        if (caps.range == 0.0) return true;
        return caps.range > 0.0 && caps.range <= 2e12 && caps.units_per_second > 0.0 &&
            std::isfinite(caps.units_per_second) && travel::valid_quantity(caps.joules_per_unit);
    };
    if (!valid_profile(profile.local) || !valid_profile(profile.interstellar)) {
        info.status = search::SearchStatus::InvalidCost;
        return {false, route_search_error(info), {}, info.status, 0, info};
    }
    const auto result = network.search_route(from, to, profile, remaining, limits);
    info.status = result.status;
    info.expanded = result.metrics.expanded;
    info.coverage = result.status == search::SearchStatus::NoPath ? RouteCoverage::Exhausted :
        result.status == search::SearchStatus::Found ? RouteCoverage::SampleLimit :
        result.status == search::SearchStatus::BudgetExceeded ? RouteCoverage::BudgetLimit : RouteCoverage::Interrupted;
    if (result.status == search::SearchStatus::NoPath) {
        // Отсутствие пути в снимке, обрезанном запасом, само по себе не доказывает разрыв.
        constexpr auto unbounded = std::numeric_limits<double>::max();
        auto proof_limits = limits;
        proof_limits.max_expansions -= std::min(proof_limits.max_expansions, info.expanded);
        const auto proof = network.search_route(from, to, profile, {unbounded, unbounded}, proof_limits);
        info.expanded += proof.metrics.expanded;
        if (proof.is_found()) {
            info.refusal = RouteRefusal::ResourceLimited;
            info.status = search::SearchStatus::Found;
            info.coverage = RouteCoverage::Interrupted;
        } else {
            info.status = proof.status;
            info.coverage = proof.status == search::SearchStatus::NoPath ? RouteCoverage::Exhausted :
                proof.status == search::SearchStatus::BudgetExceeded ? RouteCoverage::BudgetLimit : RouteCoverage::Interrupted;
        }
    }
    if (!result.is_found() || result.path.empty())
        return {false, route_search_error(info), {}, info.status, info.expanded, info};
    Route route;
    route.success = true;
    route.hybrid_profile = profile;
    route.graph_revision = graph.revision();
    route.total_cost = result.cost;
    route.node_ids.push_back(graph.find_node_by_beacon(from)->id);
    route.beacon_ids.push_back(from);
    info.examined = 1;
    travel::Tick duration{};
    for (const auto& leg : result.path) {
        if (leg.quote.metrics.duration > std::numeric_limits<travel::Tick>::max() - duration) {
            info.status = search::SearchStatus::CostLimitReached;
            return {false, route_search_error(info), {}, info.status, info.expanded, info};
        }
        duration += leg.quote.metrics.duration;
        if (!travel::debit(remaining, leg.quote.metrics.use)) {
            info.refusal = RouteRefusal::ResourceLimited;
            info.resource_rejected = 1;
            return {false, route_search_error(info), {}, info.status, info.expanded, info};
        }
        const auto a = graph.find_node_by_beacon(leg.from)->id;
        const auto b = graph.find_node_by_beacon(leg.to)->id;
        route.legs.push_back({leg.edge.value_or(graph::EdgeId{std::numeric_limits<std::uint32_t>::max()}),
            {a}, {b}, leg.quote});
        route.implicit_legs.push_back(leg.implicit);
        route.node_ids.push_back(b);
        route.beacon_ids.push_back(leg.to);
        route.total_risk += leg.quote.metrics.hazard;
    }
    route.total_estimated_time = static_cast<double>(duration) / travel::ticks_per_second;
    return {true, {}, {std::move(route)}, info.status, info.expanded, info};
}

} // namespace sim
