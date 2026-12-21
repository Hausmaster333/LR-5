#include "worldgen/hybrid_search.hpp"
#include "sim/simulation.hpp"

#include "worldgen/connectivity.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace sim {

std::vector<Simulation::GeneratedSystemRef> Simulation::install_generated_region(
    const worldgen::World& region, GeneratedRegionProfile profile, std::span<const GeneratedRegionEntry> entries) {
    const auto positive = [](double value) { return travel::valid_quantity(value) && value > 0; };
    if (!positive(profile.star_mass) || !positive(profile.star_radius) ||
        !positive(profile.beacon_orbit_radius) || profile.beacon_orbit_radius <= profile.star_radius ||
        !positive(profile.activation_radius) || !positive(profile.safe_exit_radius) ||
        profile.safe_exit_radius > profile.activation_radius || !positive(profile.link_ly_per_second) ||
        !profile.galaxy_rows || !std::isfinite(profile.galaxy_origin.x) || !std::isfinite(profile.galaxy_origin.y) ||
        !std::isfinite(profile.galaxy_lane_spacing.x) || !std::isfinite(profile.galaxy_lane_spacing.y))
        throw std::invalid_argument("invalid generated region profile");
    static_cast<void>(worldgen::analyze(region));
    if (std::ranges::any_of(spacecraft_list, [](const auto& ship) { return ship.warp_drive.active(); }))
        throw std::logic_error("cannot install a region during travel");

    Universe next = universe_state;
    auto serial = next_entity_id;
    const auto allocate_id = [&] {
        if (serial == std::numeric_limits<std::uint32_t>::max()) throw std::overflow_error("world ID");
        return serial++;
    };
    auto& graph = next.navigation_network.route_graph;
    std::vector<GeneratedSystemRef> result;
    std::map<std::uint32_t, std::size_t> galleries;
    std::map<spatial::Id, std::uint32_t> nodes;
    std::map<spatial::Id, std::uint32_t> source_galaxies;
    for (const auto& item : region.systems) {
        if (!spatial::valid(item.location.point) || item.name.empty()) throw std::invalid_argument("generated system");
        if (!galleries.contains(item.galaxy)) {
            galleries.emplace(item.galaxy, next.galaxies.size());
            Galaxy galaxy;
            galaxy.id = allocate_id();
            galaxy.name = "Generated region " + std::to_string(item.galaxy);
            // Не помещаем учебные галактики поверх Млечного Пути на общей карте.
            const auto lane = next.galaxies.size();
            galaxy.universe_position_ly = profile.galaxy_origin + Vec2{
                profile.galaxy_lane_spacing.x * static_cast<double>(lane),
                profile.galaxy_lane_spacing.y * static_cast<double>(lane % profile.galaxy_rows)};
            if (!std::isfinite(galaxy.universe_position_ly.x) || !std::isfinite(galaxy.universe_position_ly.y))
                throw std::invalid_argument("generated galaxy position out of range");

            next.galaxies.push_back(std::move(galaxy));
        }
        StarSystem system;
        system.id = allocate_id();
        system.name = item.name;
        system.interstellar_position_ly = {item.location.point.x, item.location.point.y};

        CelestialBody star;
        star.id = allocate_id();
        star.type = CelestialBodyType::Star;
        star.name = item.name + " star";
        star.mass = profile.star_mass;
        star.radius = profile.star_radius;
        star.color = {255, 216, 161};
        star.body.mass = star.mass;
        system.celestial_bodies.push_back(star);

        NavigationBeacon beacon;
        beacon.id = allocate_id();
        beacon.name = item.name + " beacon";
        beacon.type = NavigationBeaconType::Interstellar;
        beacon.parent_body_id = star.id;
        beacon.activation_radius = profile.activation_radius;
        beacon.safe_exit_radius = profile.safe_exit_radius;
        beacon.orbit.semi_major_axis = profile.beacon_orbit_radius;
        beacon.body.position = {profile.beacon_orbit_radius, 0};
        system.navigation_beacons.push_back(beacon);
        orbital_motion.update(system, clock.time());

        const auto node = allocate_id();
        graph.add_node({node, beacon.id});
        nodes.emplace(item.location.id, node);
        source_galaxies.emplace(item.location.id, item.galaxy);
        result.push_back({item.location.id, system.id, beacon.id});
        next.galaxies[galleries.at(item.galaxy)].star_systems.push_back(std::move(system));
    }
    for (const auto& link : region.connections) {
        if (!travel::valid_quantity(link.distance_squared)) throw std::invalid_argument("generated connection");
        RouteEdge edge;
        edge.estimated_time = std::max(1.0, std::sqrt(link.distance_squared) / profile.link_ly_per_second);
        edge.distance_light_years = std::sqrt(link.distance_squared);
        edge.distance = edge.distance_light_years * constants::light_year;
        edge.gate_id = allocate_id();
        edge.type = RouteEdgeType::Interstellar;
        edge.available = link.enabled;
        edge.name = "Generated gate";
        if (link.a_to_b) {
            edge.from_node_id = nodes.at(link.a);
            edge.to_node_id = nodes.at(link.b);
            graph.add_edge(edge);
        }
        if (link.b_to_a) {
            edge.from_node_id = nodes.at(link.b);
            edge.to_node_id = nodes.at(link.a);
            graph.add_edge(edge);
        }
    }
    for (const auto& entry : entries) {
        const auto* departure = find_beacon(entry.departure_beacon);
        const auto* source = route_graph().find_node_by_beacon(entry.departure_beacon);
        const auto target = nodes.find(entry.target_source_id);
        if (!departure || departure->type != NavigationBeaconType::Interstellar || !source ||
            target == nodes.end() || source_galaxies.at(entry.target_source_id) != entry.target_galaxy ||
            !positive(entry.seconds) || !travel::valid_quantity(entry.distance_ly) ||
            !travel::valid_quantity(entry.risk) || !travel::valid_quantity(entry.use.fuel_kg) ||
            !travel::valid_quantity(entry.use.energy_j) ||
            !std::isfinite(entry.distance_ly * constants::light_year))
            throw std::invalid_argument("invalid generated region entry");
        RouteEdge gate;
        gate.from_node_id = source->id;
        gate.to_node_id = target->second;
        gate.estimated_time = entry.seconds;
        gate.distance_light_years = entry.distance_ly;
        gate.distance = entry.distance_ly * constants::light_year;
        gate.risk = entry.risk;
        gate.travel_use = entry.use;
        gate.gate_id = allocate_id();
        gate.type = RouteEdgeType::Intergalactic;
        gate.name = "Generated region entry " + std::to_string(entry.target_galaxy);
        graph.add_edge(gate);
        if (entry.reverse) {
            std::swap(gate.from_node_id, gate.to_node_id);
            graph.add_edge(gate);
        }
    }
    // Снимок публикуется только после подготовки индекса и всей топологии.
    auto next_lookup = build_world_lookup(next);
    universe_state = std::move(next);
    world_lookup = std::move(next_lookup);
    next_entity_id = serial;
    return result;
}

std::optional<worldgen::FreeWarpLeg> Simulation::free_warp_quote(
    const Spacecraft& ship, std::uint32_t from_id, std::uint32_t to_id, worldgen::FreeWarpProfile profile,
    std::optional<travel::Resources> available) const {
    const auto* from = find_beacon(from_id);
    const auto* to = find_beacon(to_id);
    const auto* source_system = find_star_system_for_beacon(from_id);
    const auto* target_system = find_star_system_for_beacon(to_id);
    const auto* galaxy = find_galaxy_for_beacon(from_id);
    if (!from || !to || !source_system || !target_system || !galaxy || from_id == to_id
        || galaxy != find_galaxy_for_beacon(to_id) || ship.current_system_id != source_system->id
        || (ship.body.position - from->body.position).length() > from->activation_radius) return std::nullopt;
    const bool local = source_system->id == target_system->id;
    if (!local && (from->type != NavigationBeaconType::Interstellar
        || to->type != NavigationBeaconType::Interstellar)) return std::nullopt;
    const auto region = local ? source_system->id : galaxy->id;
    const auto level = local ? worldgen::WarpScale::Local : worldgen::WarpScale::Interstellar;
    constexpr double meters_per_local_unit = 1.0e6;
    const auto position = [&](const StarSystem& system, const NavigationBeacon& beacon) {
        const auto p = local ? beacon.body.position / meters_per_local_unit : system.interstellar_position_ly;
        return worldgen::WarpPoint{{beacon.id, {p.x, p.y}}, region};
    };
    std::vector<worldgen::WarpPoint> points;
    for (const auto& system : galaxy->star_systems) {
        if (local && system.id != source_system->id) continue;
        for (const auto& beacon : system.navigation_beacons) {
            if (local || beacon.type == NavigationBeaconType::Interstellar)
                points.push_back(position(system, beacon));
        }
    }
    const worldgen::FreeWarpIndex index(level, region, points);
    const auto candidates = index.candidates(position(*source_system, *from), profile,
        available.value_or(travel::Resources{ship.fuel_mass, ship.warp_energy_j}));
    for (const auto& candidate : candidates) if (candidate.arrival == to_id) return candidate;
    return std::nullopt;
}

RoutePreviewResult Simulation::preview_free_warp(std::uint32_t target, worldgen::FreeWarpProfile profile) const {
    const auto& ship = active_spacecraft();
    const auto* start = find_nearest_beacon(ship.body.position, std::numeric_limits<double>::infinity());
    if (!ship.alive() || ship.docked() || ship.warp_drive.active() || !start)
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
    const auto& ship = active_spacecraft();
    const auto* from = find_nearest_beacon(ship.body.position, std::numeric_limits<double>::infinity());
    if (!ship.alive() || ship.docked() || ship.warp_drive.active() || !from)
        return {false, "Смешанный маршрут сейчас недоступен", {}};
    if ((from->body.position - ship.body.position).length() > from->activation_radius)
        return {false, "Корабль вне зоны стартового маяка", {}};
    return plan_hybrid_warp(ship, from->id, target, profile);
}

RoutePreviewResult Simulation::preview_known_hybrid_for_ship(
    std::uint32_t ship_id, std::uint32_t from, std::uint32_t to,
    const RouteGraph& known, travel::Resources resources,
    worldgen::HybridProfile profile, search::SearchLimits limits
) const {
    const auto* ship = find_spacecraft(ship_id);
    if (!ship) return {false, "Корабль не найден", {}, search::SearchStatus::InvalidQuery};
    return plan_hybrid_warp(*ship, from, to, profile, &known, resources, limits);
}

RoutePreviewResult Simulation::plan_hybrid_warp(const Spacecraft& ship, std::uint32_t from,
    std::uint32_t to, worldgen::HybridProfile profile, const RouteGraph* knowledge,
    std::optional<travel::Resources> available, search::SearchLimits limits) const {
    const auto graph = knowledge ? *knowledge : live_navigation_for_ship(ship.id);
    constexpr double local_unit = 1.0e6;
    std::vector<worldgen::WarpNode> nodes;
    for (const auto& galaxy : universe_state.galaxies)
        for (const auto& system : galaxy.star_systems)
            for (const auto& beacon : system.navigation_beacons)
                if (knowledge ? graph.find_node_by_beacon(beacon.id) != nullptr : beacon.jump_available) nodes.push_back({beacon.id, system.id, galaxy.id,
                    {beacon.body.position.x / local_unit, beacon.body.position.y / local_unit},
                    {system.interstellar_position_ly.x, system.interstellar_position_ly.y},
                    beacon.type == NavigationBeaconType::Interstellar});
    RouteSearchDiagnostics info;
    std::vector<worldgen::HybridLeg> edges;
    for (const auto& edge : graph.edges()) {
        const auto link = travel_link(edge);
        if (!link.open || !link.allowed || (!knowledge && !route_edge_available(edge))) continue;
        const auto quote = travel::TravelModel::estimate(link, travel_profile(RouteCostMode::Balanced));
        if (!quote) {
            info.status = link.duration_overflow ? search::SearchStatus::CostLimitReached : search::SearchStatus::InvalidCost;
            return {false, route_search_error(info), {}, info.status, 0, info};
        }
        edges.push_back({graph.find_node(edge.from_node_id)->beacon_id,
            graph.find_node(edge.to_node_id)->beacon_id, edge.id, {}, *quote});
    }
    const worldgen::HybridNetwork network(std::move(nodes), edges);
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
