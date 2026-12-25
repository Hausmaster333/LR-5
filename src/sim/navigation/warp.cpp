#include "sim/simulation.hpp"
#include "sim/navigation/warp_disturbance.hpp"
#include <random>
#include <search/algorithms.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace sim {

static double warp_preparation_for(const FlightRead& ship, const Route& route) {
    const double route_factor = std::max(1.0, route.total_estimated_time / 20.0);

    return ship.warp_drive.settings.nominal_preparation * std::sqrt(route_factor);
}

// Строит варианты маршрута от текущего маяка
RoutePreviewResult Simulation::preview_warp_routes_to_beacon(
    std::uint32_t target_beacon_id,
    RouteCostMode mode
) const {
    if (!active_spacecraft_id) return {false, "Нет активного корабля", {}};
    const FlightRead& ship = active_spacecraft();

    if (!ship.warp_available()) return {false, "Варп-привод недоступен", {}};
    if (!ship.alive()) {
        return {false, "Корабль уничтожен", {}};
    }

    if (ship.docked()) {
        return {false, "Перед варп-прыжком нужно отстыковаться", {}};
    }

    if (ship.warp_drive.active()) {
        return {false, "Варп-прыжок уже выполняется", {}};
    }

    const BeaconRead* source_beacon = find_nearest_beacon(
        ship.body.position,
        std::numeric_limits<double>::infinity()
    );

    if (!source_beacon
        || (source_beacon->body.position - ship.body.position).length()
            > source_beacon->activation_radius) {
        return {false, "Корабль вне зоны активации маяка", {}};
    }

    const BeaconRead* target_beacon = find_beacon(target_beacon_id);

    if (!target_beacon) {
        return {false, "Целевой маяк не найден", {}};
    }

    if (source_beacon->id == target_beacon->id) {
        return {false, "Корабль уже у выбранного маяка", {}};
    }

    const RouteNode* source_node = route_node_for_beacon(source_beacon->id);
    const RouteNode* target_node = route_node_for_beacon(target_beacon->id);

    if (!source_node || !target_node) {
        return {false, "Маяк не подключён к графу маршрутов", {}};
    }

    RouteSearchDiagnostics diagnostics;
    auto routes = route_planner.find_routes(
        live_navigation_for_ship(ship.id),
        source_node->id,
        target_node->id,
        mode,
        3,
        {ship.fuel_mass, ship.warp_energy_j},
        [&](const RouteEdge& edge) { return route_beacons_available(edge); }, {}, &diagnostics
    );

    if (routes.empty()) {
        return {false, route_search_error(diagnostics), {}, diagnostics.status, diagnostics.expanded, diagnostics};
    }

    return {true, {}, std::move(routes), diagnostics.status, diagnostics.expanded, diagnostics};
}

RoutePreviewResult Simulation::preview_known_routes_for_ship(
    std::uint32_t ship_id, std::uint32_t source_beacon_id, std::uint32_t target_beacon_id,
    const NavigationView& known, travel::Resources resources, RouteCostMode mode, search::SearchLimits limits, std::size_t maximum_routes, bool conservative
) const {
    // Здесь не читаем доступность мировых ворот: план строится по снимку корабля.
    const auto* ship = find_spacecraft(ship_id);
    if (!ship || !ship->warp_available()) {
        RouteSearchDiagnostics diagnostics;
        diagnostics.status = search::SearchStatus::InvalidQuery;
        const auto reason = ship ? "Варп-привод недоступен" : "Корабль не найден";
        return {false, reason, {}, diagnostics.status, 0, diagnostics};
    }
    const auto* source = known.find_node_by_beacon(source_beacon_id);
    const auto* target = known.find_node_by_beacon(target_beacon_id);
    if (!source || !target || source == target) {
        RouteSearchDiagnostics diagnostics;
        diagnostics.status = search::SearchStatus::InvalidQuery;
        return {false, "Нет известного маршрута между разными маяками", {}, diagnostics.status, 0, diagnostics};
    }
    RouteSearchDiagnostics diagnostics;
    auto routes = route_planner.find_routes(known, source->id, target->id, mode, maximum_routes,
        resources, {}, limits, &diagnostics, conservative);
    if (routes.empty())
        return {false, route_search_error(diagnostics), {}, diagnostics.status, diagnostics.expanded, diagnostics};
    return {true, {}, std::move(routes), diagnostics.status, diagnostics.expanded, diagnostics};
}

// Поиск ограничен галактикой отправления.
std::vector<std::uint32_t> Simulation::nearby_systems(std::uint32_t source, double range_ly) const {
    const auto found = world_lookup.systems.find(source);
    if (found == world_lookup.systems.end() || !(range_ly >= 0 && range_ly <= 2e12)) return {};
    const auto pos = found->second;
    const auto origin = universe_state.galaxies[pos.galaxy].star_systems[pos.system].interstellar_position_ly;
    std::vector<std::uint32_t> result;
    for (auto item : world_lookup.system_indices[pos.galaxy].query_radius({origin.x, origin.y}, range_ly))
        if (item.id != source && (item.point.x != origin.x || item.point.y != origin.y)) result.push_back(item.id);
    std::ranges::sort(result);
    return result;
}

WarpCommandResult Simulation::start_expedition(std::uint32_t ship_id, std::uint32_t destination,
                                              Vec2 exit, worldgen::FreeWarpProfile profile,
                                              std::optional<std::uint32_t> anchor) {
    auto ship = write_flight(ship_id);
    if (!ship || ship->warp_drive.active())
        return {false, "Корабль недоступен", WarpIssue::ShipUnavailable};
    WarpDrive next = ship->warp_drive.idle_with_settings();
    next.route.expedition = Expedition{ship->current_system_id, destination, exit, profile, anchor};
    const auto check = check_warp_admission(ship->read, next.route, 0);
    if (!check.quote) return {false, check.issue == WarpIssue::Storm ? "Варп-шторм" : "Переход к координате недоступен", check.issue};
    next.route.total_estimated_time = double(check.quote->metrics.duration) / travel::ticks_per_second;
    next.preparation_duration = warp_preparation_for(ship->read, next.route);
    next.state = WarpState::Preparing;
    next.automatic_replan = false;
    activate_warp_work(ship_id);
    ship->warp_drive = std::move(next);
    return {true, {}, WarpIssue::None};
}

WarpCommandResult Simulation::start_warp_route(const Route& route) {
    return start_warp_route_for_ship(active_spacecraft_id, route);
}

WarpCommandResult Simulation::start_warp_route_for_ship(std::uint32_t ship_id, const Route& route,
                                                       bool automatic_replan) {
    auto found = write_flight(ship_id);
    if (!found) {
        return {false, "Корабль не найден", WarpIssue::ShipUnavailable};
    }
    FlightWrite& ship = *found;
    if (!ship.warp_available()) return {false, "Варп-привод недоступен", WarpIssue::ShipUnavailable};

    if (route.expedition || route.beacon_ids.size() < 2 || route.legs.empty()) {
        return {false, "Маршрут повреждён", WarpIssue::NoFeasibleRoute};
    }

    if (ship.warp_drive.active()) {
        return {false, "Варп-прыжок уже выполняется", WarpIssue::ShipUnavailable};
    }
    const auto admission = check_warp_admission(ship.read, route, 0);
    if (admission.issue != WarpIssue::None) {
        const auto message = [&] {
            switch (admission.issue) {
                case WarpIssue::ShipUnavailable: return "Корабль не готов к переходу";
                case WarpIssue::DepartureChanged: return "Корабль вне зоны стартового маяка";
                case WarpIssue::Storm: return "Переход перекрыт варп-штормом";
                case WarpIssue::GateClosed: return "Переход закрыт";
                case WarpIssue::AccessDenied: return "Нет допуска";
                case WarpIssue::InsufficientResources: return "Недостаточно ресурсов";
                default: return "Маршрут повреждён или недоступен";
            }
        };
        return {false, message(), admission.issue};
    }
    if (!route_is_valid(route)) {
        return {false, "Маршрут повреждён или содержит недоступное ребро", WarpIssue::NoFeasibleRoute};
    }

    WarpDrive next = ship.warp_drive.idle_with_settings();
    next.state = WarpState::Preparing;
    next.automatic_replan = automatic_replan;
    next.route = route;
    next.preparation_duration = warp_preparation_for(ship.read, route);
    activate_warp_work(ship.id);
    ship.warp_drive = std::move(next);

    return {true, {}};
}

bool Simulation::set_warp_conditions(graph::EdgeId id, WarpConditions conditions) {
    return universe_state.navigation_network.set_conditions(id, conditions);
}

bool Simulation::set_warp_edge_status(graph::EdgeId id, bool open, bool allowed) {
    return universe_state.navigation_network.set_edge_status(id, open, allowed);
}

bool Simulation::cancel_warp_route() {
    return cancel_warp_route_for_ship(active_spacecraft_id);
}

bool Simulation::cancel_warp_route_for_ship(std::uint32_t ship_id) {
    auto ship = write_flight(ship_id);
    if (!ship) return false;
    auto& warp = ship->warp_drive;
    if (warp.execution.state != WarpState::Preparing && warp.execution.state != WarpState::Opening) return false;
    warp = warp.idle_with_settings();
    warp.write().issue = WarpIssue::Cancelled;
    return true;
}

Simulation::WarpAdmission Simulation::check_warp_admission(const FlightRead& ship, const Route& route,
    std::size_t leg, bool departure_only) const {
    const auto reject = [](WarpIssue issue) { return WarpAdmission{issue, std::nullopt}; };
    const auto* ports = world_entities().try_get<DockingPorts>(world_entities().resolve(ship.id));
    if ((ports && ports->docked_mass.mass > 0) || !ship.warp_available() || !ship.alive() || ship.docked() ||
        (ship.warp_drive.execution.state != WarpState::Idle && ship.warp_drive.execution.state != WarpState::Preparing &&
         ship.warp_drive.execution.state != WarpState::Opening)) return reject(WarpIssue::ShipUnavailable);
    if (route.expedition) {
        const auto& trip = *route.expedition;
        if (trip.source != ship.current_system_id) return reject(WarpIssue::DepartureChanged);
        const auto& profile = trip.profile;
        const bool local = trip.source == trip.destination;
        if (!(profile.range > 0 && std::isfinite(profile.range)) ||
            (!local && !std::ranges::binary_search(nearby_systems(trip.source, profile.range), trip.destination)) ||
            !std::isfinite(trip.exit.length())
            || !(profile.units_per_second > 0 && std::isfinite(profile.units_per_second))
            || !travel::valid_quantity(profile.joules_per_unit)) return reject(WarpIssue::NoFeasibleRoute);
        const auto point = [&](auto id) {
            const auto pos = world_lookup.systems.at(id);
            return universe_state.galaxies[pos.galaxy].star_systems[pos.system].interstellar_position_ly;
        };
        // Единицы профиля совпадают с гибридным поиском. Внутри системы это миллионы метров.
        const double distance = local ? (trip.exit - ship.body.position).length() / 1e6 :
            (point(trip.source) - point(trip.destination)).length();
        if (!(distance > 0 && distance <= profile.range)) return reject(WarpIssue::NoFeasibleRoute);
        // Постоянно занятая центральной звездой точка никогда не освободится.
        const auto pos = world_lookup.systems.at(trip.destination);
        const auto& system = universe_state.galaxies[pos.galaxy].star_systems[pos.system];
        if (local && !warp_exit_clear(ship, system, trip.exit, angle_of(trip.exit - ship.body.position)))
            return reject(WarpIssue::NoFeasibleRoute);
        if (trip.anchor) {
            if (local) return reject(WarpIssue::NoFeasibleRoute);
            if (const auto* body = find_celestial_body(system, *trip.anchor)) {
                if (trip.exit.length() <= body->radius + ship.bounding_radius) return reject(WarpIssue::NoFeasibleRoute);
            } else {
                const auto* beacon = map_system_for_beacon(*trip.anchor) == &system ? map_beacon(*trip.anchor) : nullptr;
                if (!beacon || !beacon->jump_available || trip.exit.length() > beacon->activation_radius)
                    return reject(WarpIssue::NoFeasibleRoute);
            }
        } else if (!circular_pair || circular_pair->system != trip.destination) {
            for (const auto& body : system.celestial_bodies) {
                if (!body.parent_body_id && trip.exit.length() <= body.radius + ship.bounding_radius)
                    return reject(WarpIssue::NoFeasibleRoute);
            }
        }
        const auto weather = regional_weather(trip.source, trip.destination, ship.id);
        if (weather.blocked) return reject(WarpIssue::Storm);
        const auto duration = travel::duration_ticks(distance / profile.units_per_second);
        if (!duration) return reject(WarpIssue::NoFeasibleRoute);
        const travel::Resources use{0, distance * profile.joules_per_unit};
        const auto quote = travel::TravelModel::estimate(
            {travel::Passage::Corridor, 0, true, true, {*duration, use, 0}}, {});
        if (!quote) return reject(WarpIssue::NoFeasibleRoute);
        if (!travel::can_pay({ship.fuel_mass, ship.warp_energy_j}, use))
            return reject(WarpIssue::InsufficientResources);
        return {WarpIssue::None, quote, weather.strength};
    }
    if (leg >= route.legs.size() || leg >= route.beacon_ids.size() || leg >= route.node_ids.size() ||
        route.beacon_ids.size() - leg < 2 || route.node_ids.size() - leg < 2)
        return reject(WarpIssue::NoFeasibleRoute);

    const auto from_id = route.beacon_ids[leg];
    const auto to_id = route.beacon_ids[leg + 1];
    const auto* from = find_beacon(from_id);
    const auto* from_system = find_star_system_for_beacon(from_id);
    const auto finite = [](Vec2 point) { return std::isfinite(point.x) && std::isfinite(point.y); };
    if (!from || !from_system || from_system->id != ship.current_system_id ||
        !finite(ship.body.position) || !finite(from->body.position) ||
        !travel::valid_quantity(from->activation_radius) ||
        (ship.body.position - from->body.position).length() > from->activation_radius)
        return reject(WarpIssue::DepartureChanged);
    if (departure_only) return {};
    const auto* to = find_beacon(to_id);
    const auto* to_system = find_star_system_for_beacon(to_id);
    if (!to || !to_system || from_id == to_id || !finite(to->body.position))
        return reject(WarpIssue::NoFeasibleRoute);
    if (!from->jump_available || !to->jump_available) return reject(WarpIssue::GateClosed);
    const auto* from_node = route_node_for_beacon(from_id);
    const auto* to_node = route_node_for_beacon(to_id);
    const auto& segment = route.legs[leg];
    if (!from_node || !to_node || route.node_ids[leg] != from_node->id ||
        route.node_ids[leg + 1] != to_node->id || segment.from.value != from_node->id ||
        segment.to.value != to_node->id) return reject(WarpIssue::NoFeasibleRoute);

    WarpAdmission result;
    if (const auto* implicit = route.implicit_at(leg)) {
        if (segment.edge.value != std::numeric_limits<std::uint32_t>::max() || !route.hybrid_profile ||
            implicit->departure != from_id || implicit->arrival != to_id) return reject(WarpIssue::NoFeasibleRoute);
        const auto caps = implicit->scale == worldgen::WarpScale::Local
            ? route.hybrid_profile->local : route.hybrid_profile->interstellar;
        // Отделяем существование свободного пути от оплаты; обе проверки выполняются при допуске.
        constexpr auto unbounded = std::numeric_limits<double>::max();
        const auto weather = regional_weather(from_system->id, to_system->id, ship.id);
        if (weather.blocked) return reject(WarpIssue::Storm);
        result.storm = weather.strength;
        const auto live = free_warp_quote(ship, from_id, to_id, caps, travel::Resources{unbounded, unbounded});
        if (!live || live->scale != implicit->scale || live->scope != implicit->scope)
            return reject(WarpIssue::NoFeasibleRoute);
        result.quote = live->quote;
    } else {
        const auto* edge = route_graph().find_edge(segment.edge);
        if (!edge || edge->from_node_id != from_node->id || edge->to_node_id != to_node->id)
            return reject(WarpIssue::NoFeasibleRoute);
        const auto state = passage_state(*edge, ship.id);
        if (!state.open()) return reject(state.weather.blocked ? WarpIssue::Storm : WarpIssue::GateClosed);
        result.storm = state.weather.strength;
        if (!edge_access_for_ship(ship.id, *edge)) return reject(WarpIssue::AccessDenied);
        auto link = travel_link(*edge);
        link.metrics.hazard = adjusted_risk(ship.id, *edge, state);
        result.quote = travel::TravelModel::estimate(link, travel_profile(route.cost_mode));
    }
    if (!result.quote) return reject(WarpIssue::NoFeasibleRoute);
    if (!travel::can_pay({ship.fuel_mass, ship.warp_energy_j}, result.quote->metrics.use))
        return reject(WarpIssue::InsufficientResources);
    return result;
}

bool Simulation::route_beacons_available(const RouteEdge& edge) const {
    const auto* from = route_graph().find_node(edge.from_node_id);
    const auto* to = route_graph().find_node(edge.to_node_id);
    const auto* source = from ? map_beacon(from->beacon_id) : nullptr;
    const auto* destination = to ? map_beacon(to->beacon_id) : nullptr;
    return source && destination && source->jump_available && destination->jump_available;
}

void Simulation::activate_warp_work(std::uint32_t ship_id) {
    const auto found = std::lower_bound(warp_work.begin(), warp_work.end(), ship_id);
    if (found == warp_work.end() || *found != ship_id) warp_work.insert(found, ship_id);
}

void Simulation::collect_warp_phase_work(std::vector<PendingWarp>& pending) {
    // Снимок участников только на одну границу без структурных изменений ECS.
    // Прибывшие на этой границе начинают отсчёт Exiting со следующего тика.
    pending.clear();
    pending.reserve(warp_work.size());
    auto& world = world_entities();
    std::erase_if(warp_work, [&](const auto id) {
        const auto entity = world.resolve(id);
        const auto* ship = std::as_const(spacecraft_list).find(entity);
        if (!ship || !ship->warp_drive.active() || ship->warp_drive.execution.state == WarpState::Transit) return true;
        pending.push_back({ship, &world.get<WarpExecution>(entity)});
        return false;
    });
}

void Simulation::process_warp_boundary(const std::vector<PendingWarp>& pending) {
    ArrivalIndex arrivals;
    bool indexed = false;
    while (const auto event = scheduler.pop_due(clock.tick())) {
        auto ship = write_flight(event->ship);
        if (!ship || ship->warp_drive.execution.state != WarpState::Transit
            || ship->warp_drive.transit_id() != event->operation) continue;
        auto& warp = ship->warp_drive;
        // Индекс живёт одну границу тика. Каждый успешный выход сразу виден остальным.
        if (!indexed) {
            for (const auto& vessel : std::as_const(spacecraft_list))
                if (vessel.physically_present()) arrivals[vessel.current_system_id].push_back(&vessel);
            indexed = true;
        }
        if (!execute_warp_segment(*ship, arrivals)) {
            if (clock.tick() == std::numeric_limits<SimTick>::max()) {
                throw std::overflow_error("transit retry exceeds simulation time");
            }
            scheduler.schedule(clock.tick(), clock.tick() + 1, ScheduledKind::TransitExit,
                               ship->id, warp.transit_id());
            warp.write().issue = WarpIssue::WaitingExit;
            continue;
        }
        activate_warp_work(ship->id);
        warp.write().issue = WarpIssue::None;

        warp.write().delay_ticks = 0;
        warp.write().exit_offset = {};
        warp.write().state = WarpState::Exiting;
        warp.write().phase_ticks = 0;
        warp.write().state_timer = 0;
    }
    // На каждой границе обновляем таймер. Полный доступ к полёту нужен только при смене фазы или отмене перехода.
    for (auto [ship, execution] : pending) {
        const auto id = ship->id;
        if (!ship->alive() || ship->docked()) {
            auto flight = write_flight(id);
            finish_warp_phase(*flight);
            continue;
        }
        auto& warp = *execution;
        if (warp.phase_ticks < std::numeric_limits<travel::Tick>::max()) ++warp.phase_ticks;
        warp.state_timer = static_cast<double>(warp.phase_ticks) / travel::ticks_per_second;
        const auto& drive = ship->warp_drive;
        double duration = 0;
        switch (warp.state) {
            case WarpState::Preparing: duration = warp.preparation_duration; break;
            case WarpState::Opening: duration = drive.settings.opening_duration; break;
            case WarpState::Exiting: duration = drive.settings.exit_duration; break;
            case WarpState::Cooldown: duration = drive.settings.cooldown_duration; break;
            default: continue;
        }
        const auto target = travel::duration_ticks(duration);
        if (duration == 0 || (target && warp.phase_ticks >= *target)) {
            auto flight = write_flight(id);
            finish_warp_phase(*flight);
        }
    }
}

void Simulation::finish_warp_phase(FlightWrite& ship) {
    auto& warp = ship.warp_drive;
    auto& execution = warp.write();
    if (!ship.alive() || ship.docked()) {
        warp = warp.idle_with_settings();
        execution.issue = WarpIssue::ShipUnavailable;
        return;
    }

    const auto reset_timer = [&] {
        execution.phase_ticks = 0;
        execution.state_timer = 0;
    };

    if (execution.state == WarpState::Preparing) {
        const auto admission = check_warp_admission(ship.read, execution.route, execution.current_route_index, true);
        if (admission.issue != WarpIssue::None) {
            warp = warp.idle_with_settings();
            execution.issue = admission.issue;
            return;
        }

        execution.state = WarpState::Opening;
        reset_timer();
        return;
    }

    if (execution.state == WarpState::Opening) {
        const auto i = execution.current_route_index;
        if (!execution.route.expedition && (i >= execution.route.legs.size() || i + 1 >= execution.route.beacon_ids.size())) {
            warp = warp.idle_with_settings();
            return;
        }
        const auto admission = check_warp_admission(ship.read, execution.route, i);
        const auto& quote = admission.quote;
        if (admission.issue != WarpIssue::None) {
            if (!execution.automatic_replan || admission.issue == WarpIssue::DepartureChanged ||
                admission.issue == WarpIssue::ShipUnavailable) {
                warp = warp.idle_with_settings();
                execution.issue = admission.issue;
                return;
            }
            const auto* from = route_node_for_beacon(execution.route.beacon_ids[i]);
            const auto* to = route_node_for_beacon(execution.route.beacon_ids.back());
            const auto routes = execution.route.hybrid_profile
                ? plan_hybrid_warp(ship.read, execution.route.beacon_ids[i], execution.route.beacon_ids.back(),
                    *execution.route.hybrid_profile).routes
                : from && to ? route_planner.find_routes(live_navigation_for_ship(ship.id), from->id, to->id, execution.route.cost_mode,
                    3, {ship.fuel_mass, ship.warp_energy_j},
                    [&](const RouteEdge& candidate) { return route_beacons_available(candidate); })
                : std::vector<Route>{};
            if (routes.empty() || routes.front().legs.empty()
                || (routes.front().legs.front().edge == execution.route.legs[i].edge
                    && routes.front().beacon_ids[1] == execution.route.beacon_ids[i + 1])) {
                warp = warp.idle_with_settings();
                execution.issue = admission.issue;
                return;
            }
            auto next = routes.front();
            if (execution.route.hybrid_profile) {
                if (next.implicit_legs.empty()) next.implicit_legs.resize(next.legs.size());
                next.implicit_legs.insert(next.implicit_legs.begin(), execution.route.implicit_legs.begin(),
                    execution.route.implicit_legs.begin() + i);
                next.hybrid_profile = execution.route.hybrid_profile;
            }

            next.legs.insert(next.legs.begin(), execution.route.legs.begin(), execution.route.legs.begin() + i);
            next.beacon_ids.insert(next.beacon_ids.begin(), execution.route.beacon_ids.begin(),
                execution.route.beacon_ids.begin() + i);
            next.node_ids.insert(next.node_ids.begin(), execution.route.node_ids.begin(), execution.route.node_ids.begin() + i);
            execution.route = std::move(next);
            execution.issue = WarpIssue::None;
            execution.state = WarpState::Preparing;
            reset_timer();
            return;
        }
        WarpDisturbance disturbance;
        if (warp_disturbances) {
            // Отдельный поток для этого перехода. Повтор выхода и порядок обхода флота на него не влияют.
            const auto time = clock.tick();
            std::seed_seq key{seed_value, std::uint32_t(time), std::uint32_t(time >> 32),
                              std::uint32_t(ship.id), std::uint32_t(ship.current_system_id)};
            std::mt19937 samples(key);
            const double encounter = std::ldexp(double(samples()), -32);
            const double bearing = std::ldexp(double(samples()), -32);
            const auto& route = execution.route;
            const auto* edge = route.expedition || route.implicit_at(i) ? nullptr :
                route_graph().find_edge(route.legs[i].edge);
            const bool guided = !route.expedition || (route.expedition->anchor &&
                map_system_for_beacon(*route.expedition->anchor) == map_system(route.expedition->destination));
            const auto gate = edge && edge->departure_gate_id ? std::optional{passage_integrity(*edge)} : std::nullopt;
            WarpConditions environment = edge ? edge->conditions : WarpConditions{};
            environment.storm = admission.storm * (1 - 0.5 * ship.warp_drive.settings.storm_protection);
            disturbance = warp_disturbance(environment, guided, gate, encounter, bearing);
        }
        const auto room = std::numeric_limits<SimTick>::max() - clock.tick();
        if (quote->metrics.duration == 0 || quote->metrics.duration > room
            || disturbance.delay > room - quote->metrics.duration
            || warp_transit_sequence == std::numeric_limits<std::uint64_t>::max()) {
            throw std::overflow_error("invalid transit deadline or token");
        }
        const auto duration = quote->metrics.duration + disturbance.delay;
        scheduler.schedule(clock.tick(), clock.tick() + duration,
                           ScheduledKind::TransitExit, ship.id, warp_transit_sequence + 1);
        execution.issue = WarpIssue::None;
        execution.entry_storm = admission.storm;
        execution.delay_ticks = disturbance.delay;
        execution.exit_offset = disturbance.offset;
        execution.transit_ticks = duration;
        execution.admitted_tick = clock.tick();
        const auto transit_id = ++warp_transit_sequence;
        execution.transit_duration = static_cast<double>(duration) / travel::ticks_per_second;
        ship.set_fuel(ship.fuel_mass - quote->metrics.use.fuel_kg);
        ship.set_warp_energy(ship.warp_energy_j - quote->metrics.use.energy_j);
        ship.enter_transit(transit_id);
        execution.state = WarpState::Transit;
        reset_timer();
        return;
    }

    if (execution.state == WarpState::Exiting) {
        execution.state = WarpState::Cooldown;
        reset_timer();
        return;
    }

    if (execution.state == WarpState::Cooldown) {
        if (execution.current_route_index + 1 < execution.route.beacon_ids.size()) {
            execution.state = WarpState::Preparing;
            reset_timer();
            return;
        }

        warp = warp.idle_with_settings();
    }
}

// Переносит корабль к следующему маяку маршрута
bool Simulation::execute_warp_segment(FlightWrite& ship, ArrivalIndex& arrivals) {
    auto& warp = ship.warp_drive;

    const auto arrive = [&](const WorldSystem& system, Vec2 exit, Vec2 direction, Vec2 velocity,
                            const BeaconRead* anchor = nullptr) {
        const auto angle = angle_of(direction);
        const auto offset = warp.execution.exit_offset;
        const auto shifted = exit + offset;
        // Если возмущённая точка недоступна, проверяем штатную. Никогда не игнорируем коллизию.
        if (offset.length_squared() > 0 && (!anchor ||
            (shifted - anchor->body.position).length() <= anchor->activation_radius) &&
            warp_exit_clear(ship.read, system, shifted, angle, &arrivals))
            exit = shifted;
        else if (!warp_exit_clear(ship.read, system, exit, angle, &arrivals)) return false;
        arrivals[system.id].push_back(find_spacecraft(ship.id));
        ship.current_system_id = system.id;
        auto& world = world_entities();
        if (auto* lock = world.try_get<TargetLock>(world.resolve(ship.id))) lock->selected_target.reset();
        if (ship.id == active_spacecraft_id) active_star_system_id = system.id;
        ship.previous_position = ship.body.position = exit;
        ship.previous_angle = ship.body.angle = angle;
        ship.body.velocity = velocity + direction * 25.0;
        ship.body.clear_accumulators();
        ++warp.write().current_route_index;
        return true;
    };
    if (warp.execution.route.expedition) {
        const auto& trip = *warp.execution.route.expedition;
        const auto* target = find_star_system(trip.destination);
        const auto* source = find_star_system(trip.source);
        if (!target || !source) return false;
        const bool local = trip.source == trip.destination;
        const auto direction = local ? (trip.exit - ship.body.position).normalized() :
            (target->interstellar_position_ly - source->interstellar_position_ly).normalized();
        if (trip.anchor) {
            if (const auto* body = find_celestial_body(*target, *trip.anchor))
                return arrive(*target, body->body.position + trip.exit, direction, body->body.velocity);
            const auto* anchor = find_beacon(*trip.anchor);
            return anchor && arrive(*target, anchor->body.position + trip.exit, direction, anchor->body.velocity, anchor);
        }
        return arrive(*target, trip.exit, direction, local ? ship.body.velocity : Vec2{});
    }

    if (warp.execution.current_route_index + 1 >= warp.execution.route.beacon_ids.size()) {
        return false;
    }

    const BeaconRead* source = find_beacon(
        warp.execution.route.beacon_ids[warp.execution.current_route_index]
    );
    const BeaconRead* target = find_beacon(
        warp.execution.route.beacon_ids[warp.execution.current_route_index + 1]
    );

    if (!source || !target) {
        return false;
    }

    const WorldSystem* source_system = find_star_system_for_beacon(source->id);
    const WorldSystem* target_system = find_star_system_for_beacon(target->id);
    const WorldGalaxy* source_galaxy = map_galaxy_for_beacon(source->id);
    const WorldGalaxy* target_galaxy = map_galaxy_for_beacon(target->id);

    if (!source_system || !target_system || !source_galaxy || !target_galaxy) {
        return false;
    }

    Vec2 direction = target->body.position - source->body.position;

    if (source_galaxy->id != target_galaxy->id) {
        direction = target_galaxy->universe_position_ly
            - source_galaxy->universe_position_ly;
    } else if (source_system->id != target_system->id) {
        direction = target_system->interstellar_position_ly
            - source_system->interstellar_position_ly;
    }

    direction = direction.length_squared() <= 1e-9
        ? Vec2{1.0, 0.0}
        : direction.normalized();

    const Vec2 exit = target->body.position + direction * target->safe_exit_radius;
    if (arrive(*target_system, exit, direction, target->body.velocity, target)) return true;
    if (warp.execution.route.implicit_at(warp.execution.current_route_index)) return false;

    // Равномерно пробуем область вокруг штатного выхода. При повторе меняем фазу поиска.
    constexpr unsigned samples = 256;
    const auto radius = target->safe_exit_radius * 0.5;
    const auto offset = (warp.transit_id() + clock.tick()) % samples;
    for (unsigned i = 0; i < samples; ++i) {
        const auto angle = 2 * constants::pi * ((offset + 97 * i) % samples) / samples;
        const auto distance = radius * std::sqrt((i + 1.0) / samples);
        const auto point = exit + rotated(direction, angle) * distance;
        if ((point - target->body.position).length() > target->activation_radius) continue;
        if (arrive(*target_system, point, direction, target->body.velocity, target)) return true;
    }
    return false;
}

} // namespace sim
