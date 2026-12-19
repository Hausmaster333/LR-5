#include "sim/Simulation.hpp"
#include <search/algorithms.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace sim {

static double warp_preparation_for(const Spacecraft& ship, const Route& route) {
    const double class_factor = ship.spacecraft_class == SpacecraftClass::Interceptor ? 1.0
        : ship.spacecraft_class == SpacecraftClass::MediumCruiser ? 1.7
        : 2.6;
    const double route_factor = std::max(1.0, route.total_estimated_time / 20.0);

    return 5.0 * class_factor * std::sqrt(route_factor);
}

// Строит варианты маршрута от текущего маяка
RoutePreviewResult Simulation::preview_warp_routes_to_beacon(
    std::uint32_t target_beacon_id,
    RouteCostMode mode
) const {
    const Spacecraft& ship = active_spacecraft();

    if (!ship.alive()) {
        return {false, "Корабль уничтожен", {}};
    }

    if (ship.docked()) {
        return {false, "Перед варп-прыжком нужно отстыковаться", {}};
    }

    if (ship.warp_drive.active()) {
        return {false, "Варп-прыжок уже выполняется", {}};
    }

    const NavigationBeacon* source_beacon = find_nearest_beacon(
        ship.body.position,
        std::numeric_limits<double>::infinity()
    );

    if (!source_beacon
        || (source_beacon->body.position - ship.body.position).length()
            > source_beacon->activation_radius) {
        return {false, "Корабль вне зоны активации маяка", {}};
    }

    const NavigationBeacon* target_beacon = find_beacon(target_beacon_id);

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

    std::vector<Route> routes = route_planner.find_routes(
        live_navigation_for_ship(ship.id),
        source_node->id,
        target_node->id,
        mode,
        3,
        {ship.fuel_mass, ship.warp_energy_j},
        [&](const RouteEdge& edge) { return route_edge_available(edge); }
    );

    if (routes.empty()) {
        return {false, "Маршрут не найден", {}};
    }

    return {true, {}, routes};
}

RoutePreviewResult Simulation::preview_known_routes_for_ship(
    std::uint32_t ship_id, std::uint32_t source_beacon_id, std::uint32_t target_beacon_id,
    const RouteGraph& known, travel::Resources resources, RouteCostMode mode, search::SearchLimits limits
) const {
    // Здесь не читаем доступность мировых ворот: план строится по снимку корабля.
    if (!find_spacecraft(ship_id)) {
        return {false, "Корабль не найден", {}};
    }
    const auto* source = known.find_node_by_beacon(source_beacon_id);
    const auto* target = known.find_node_by_beacon(target_beacon_id);
    if (!source || !target || source == target) {
        return {false, "Нет известного маршрута между разными маяками", {}};
    }
    RouteSearchDiagnostics diagnostics;
    auto routes = route_planner.find_routes(known, source->id, target->id, mode, 3,
        resources, {}, limits, &diagnostics);
    const auto status = diagnostics.outcome == search::YenStatus::BudgetExceeded ?
        search::SearchStatus::BudgetExceeded : routes.empty() ?
        search::SearchStatus::CostLimitReached : search::SearchStatus::Found;
    if (routes.empty()) {
        return {false, "В проверенных вариантах маршрут не найден", {}, status, diagnostics.expanded};
    }
    return {true, {}, std::move(routes), status, diagnostics.expanded};
}

// Запускает выбранный маршрут
WarpCommandResult Simulation::start_warp_route(const Route& route) {
    return start_warp_route_for_ship(active_spacecraft().id, route);
}

WarpCommandResult Simulation::start_warp_route_for_ship(std::uint32_t ship_id, const Route& route,
                                                       bool automatic_replan) {
    auto* found = find_spacecraft(ship_id);
    if (!found) {
        return {false, "Корабль не найден"};
    }
    Spacecraft& ship = *found;

    if (route.beacon_ids.size() < 2 || route.legs.empty()) {
        return {false, "Маршрут повреждён", WarpIssue::NoFeasibleRoute};
    }

    if (!ship.alive()) {
        return {false, "Корабль уничтожен"};
    }

    if (ship.docked()) {
        return {false, "Перед варп-прыжком нужно отстыковаться"};
    }

    if (ship.warp_drive.active()) {
        return {false, "Варп-прыжок уже выполняется"};
    }

    if (const auto* implicit = route.implicit_at(0)) {
        if (!route.hybrid_profile) return {false, "Профиль свободного варпа не задан"};
        const auto caps = implicit->scale == worldgen::WarpScale::Local
            ? route.hybrid_profile->local : route.hybrid_profile->interstellar;
        if (!free_warp_quote(ship, route.beacon_ids.front(), route.beacon_ids[1], caps))
            return {false, "Условия свободного варпа изменились"};
    }

    const NavigationBeacon* source_beacon = find_beacon(route.beacon_ids.front());
    const StarSystem* source_system = source_beacon
        ? find_star_system_for_beacon(source_beacon->id)
        : nullptr;

    if (!source_beacon
        || !source_system
        || source_system->id != ship.current_system_id
        || (source_beacon->body.position - ship.body.position).length()
            > source_beacon->activation_radius) {
        return {false, "Корабль вне зоны стартового маяка", WarpIssue::DepartureChanged};
    }
    if (!automatic_replan) {
        if (const auto* edge = route_graph().find_edge(route.legs.front().edge)) {
            if (!edge->available) return {false, "Переход закрыт", WarpIssue::GateClosed};
            if (!edge_access_for_ship(ship.id, *edge)) return {false, "Нет допуска", WarpIssue::AccessDenied};
        }
        if (!travel::can_pay({ship.fuel_mass, ship.warp_energy_j}, route.legs.front().quote.metrics.use))
            return {false, "Недостаточно ресурсов", WarpIssue::InsufficientResources};
    }
    if (!route_is_valid(route)) {
        return {false, "Маршрут повреждён или содержит недоступное ребро", WarpIssue::NoFeasibleRoute};
    }

    WarpDrive next;
    next.state = WarpState::Preparing;
    next.automatic_replan = automatic_replan;
    next.route = route;
    next.preparation_duration = warp_preparation_for(ship, route);
    activate_warp_work(ship.id);
    ship.warp_drive = std::move(next);

    return {true, {}};
}

bool Simulation::set_warp_edge_status(graph::EdgeId id, bool open, bool allowed) {
    return universe_state.navigation_network.route_graph.set_edge_status(id, open, allowed);
}

bool Simulation::cancel_warp_route() {
    auto& warp = active_spacecraft().warp_drive;
    if (warp.state != WarpState::Preparing && warp.state != WarpState::Opening) return false;
    warp = {};
    warp.issue = WarpIssue::Cancelled;
    return true;
}

bool Simulation::route_edge_available(const RouteEdge& edge) const {
    const auto* from = route_graph().find_node(edge.from_node_id);
    const auto* to = route_graph().find_node(edge.to_node_id);
    const auto* source = from ? find_beacon(from->beacon_id) : nullptr;
    const auto* destination = to ? find_beacon(to->beacon_id) : nullptr;
    return source && destination && source->jump_available && destination->jump_available;
}

void Simulation::activate_warp_work(std::uint32_t ship_id) {
    const auto found = std::lower_bound(warp_work.begin(), warp_work.end(), ship_id);
    if (found == warp_work.end() || *found != ship_id) warp_work.insert(found, ship_id);
}

// На каждой границе выходы освобождают очередь перед новым входом.
void Simulation::update_warp_drives(SimTick target_tick) {
    warp_work.reserve(spacecraft_list.size());
    std::vector<Spacecraft*> pending;
    while (sim_tick < target_tick) {
        pending.clear();
        // Удалённый Transit не попадает в проход автомата; просыпается по due.
        // Новая Exiting-фаза начинает отсчёт на следующей границе.
        std::erase_if(warp_work, [&](const auto id) {
            const auto* ship = find_spacecraft(id);
            return !ship || !ship->warp_drive.active() || ship->warp_drive.state == WarpState::Transit;
        });
        for (auto id : warp_work) pending.push_back(find_spacecraft(id));
        if (pending.empty()) {
            const auto deadline = scheduler.next_due();
            if (!deadline || *deadline > target_tick) {
                sim_tick = target_tick;
                break;
            }
            // Пустой интервал автомата не требует прохода по транзитным кораблям.
            sim_tick = std::max(sim_tick + 1, *deadline);
        } else {
            ++sim_tick;
        }
        while (const auto event = scheduler.pop_due(sim_tick)) {
            auto* ship = find_spacecraft(event->ship);
            if (!ship || ship->warp_drive.state != WarpState::Transit
                || ship->warp_drive.transit_id != event->operation) continue;
            auto& warp = ship->warp_drive;
            if (!execute_warp_segment(*ship)) {
                if (sim_tick == std::numeric_limits<SimTick>::max()) {
                    throw std::overflow_error("transit retry exceeds simulation time");
                }
                scheduler.schedule(sim_tick, sim_tick + 1, ScheduledKind::TransitExit,
                                   ship->id, warp.transit_id);
                warp.issue = WarpIssue::WaitingExit;
                continue;
            }
            activate_warp_work(ship->id);
            warp.issue = WarpIssue::None;
            warp.reserved_gate = 0;
            warp.transit_id = 0;
            warp.state = WarpState::Exiting;
            warp.phase_ticks = 0;
            warp.state_timer = 0;
        }
        std::stable_sort(pending.begin(), pending.end(), [](const auto* left, const auto* right) {
            return left->warp_drive.request_order < right->warp_drive.request_order;
        });
        for (auto* ship : pending) update_warp_drive(*ship);
    }
}

// Переводит один варп-автомат между фазами
void Simulation::update_warp_drive(Spacecraft& ship) {
    WarpDrive& warp = ship.warp_drive;

    if (!warp.active()) {
        return;
    }

    if (warp.state != WarpState::Transit && (!ship.alive() || ship.docked())) {
        warp = {};
        warp.issue = WarpIssue::ShipUnavailable;
        return;
    }

    if (warp.phase_ticks < std::numeric_limits<travel::Tick>::max()) ++warp.phase_ticks;
    warp.state_timer = static_cast<double>(warp.phase_ticks) / travel::ticks_per_second;
    const auto ready = [&](double duration) {
        return warp.phase_ticks >= travel::duration_ticks(duration).value_or(1);
    };
    const auto reset_timer = [&] {
        warp.phase_ticks = 0;
        warp.state_timer = 0;
    };

    if (warp.state == WarpState::Preparing
        && ready(warp.preparation_duration)) {
        if (warp.current_route_index >= warp.route.beacon_ids.size()) {
            warp = {};
            return;
        }

        const NavigationBeacon* source = find_beacon(
            warp.route.beacon_ids[warp.current_route_index]
        );
        const StarSystem* source_system = source
            ? find_star_system_for_beacon(source->id)
            : nullptr;

        if (!source
            || !source_system
            || source_system->id != ship.current_system_id
            || (ship.body.position - source->body.position).length()
                > source->activation_radius) {
            warp = {};
            warp.issue = WarpIssue::DepartureChanged;
            return;
        }

        warp.state = WarpState::Opening;
        warp.request_order = ++warp_request_sequence;
        reset_timer();
        return;
    }

    if (warp.state == WarpState::Opening
        && ready(warp.opening_duration)) {
        const auto i = warp.current_route_index;
        if (i >= warp.route.legs.size() || i + 1 >= warp.route.beacon_ids.size()) {
            warp = {};
            return;
        }
        const auto* edge = route_graph().find_edge(warp.route.legs[i].edge);
        const auto* source = find_beacon(warp.route.beacon_ids[i]);
        const auto* destination = find_beacon(warp.route.beacon_ids[i + 1]);
        const auto quote = [&]() -> std::optional<travel::Quote> {
            if (edge) {
                if (!edge_access_for_ship(ship.id, *edge)) return std::nullopt;
                auto link = travel_link(*edge);
                link.metrics.hazard = edge_risk_for_ship(ship.id, *edge);
                return travel::TravelModel::estimate(link, travel_profile(warp.route.cost_mode));
            }
            const auto* implicit = warp.route.implicit_at(i);
            if (!implicit || !warp.route.hybrid_profile) return std::nullopt;
            const auto caps = implicit->scale == worldgen::WarpScale::Local
                ? warp.route.hybrid_profile->local : warp.route.hybrid_profile->interstellar;
            const auto live = free_warp_quote(ship, warp.route.beacon_ids[i], warp.route.beacon_ids[i + 1], caps);
            if (live && live->scale == implicit->scale && live->scope == implicit->scope)
                return live->quote;
            return std::nullopt;
        }();
        if (!source || !destination || !source->jump_available || !destination->jump_available
            || !quote || !travel::can_pay({ship.fuel_mass, ship.warp_energy_j}, quote->metrics.use)) {
            if (!warp.automatic_replan) {
                const auto issue = edge && !edge->available ? WarpIssue::GateClosed :
                    edge && !edge_access_for_ship(ship.id, *edge) ? WarpIssue::AccessDenied :
                    quote && !travel::can_pay({ship.fuel_mass, ship.warp_energy_j}, quote->metrics.use) ?
                        WarpIssue::InsufficientResources : WarpIssue::NoFeasibleRoute;
                warp = {};
                warp.issue = issue;
                return;
            }
            const auto* from = route_node_for_beacon(warp.route.beacon_ids[i]);
            const auto* to = route_node_for_beacon(warp.route.beacon_ids.back());
            const auto routes = warp.route.hybrid_profile
                ? plan_hybrid_warp(ship, warp.route.beacon_ids[i], warp.route.beacon_ids.back(),
                    *warp.route.hybrid_profile).routes
                : from && to ? route_planner.find_routes(live_navigation_for_ship(ship.id), from->id, to->id, warp.route.cost_mode,
                    1, {ship.fuel_mass, ship.warp_energy_j},
                    [&](const RouteEdge& candidate) { return route_edge_available(candidate); })
                : std::vector<Route>{};
            if (routes.empty() || routes.front().legs.empty()
                || (routes.front().legs.front().edge == warp.route.legs[i].edge
                    && routes.front().beacon_ids[1] == warp.route.beacon_ids[i + 1])) {
                warp = {};
                warp.issue = WarpIssue::NoFeasibleRoute;
                return;
            }
            auto next = routes.front();
            if (warp.route.hybrid_profile) {
                if (next.implicit_legs.empty()) next.implicit_legs.resize(next.legs.size());
                next.implicit_legs.insert(next.implicit_legs.begin(), warp.route.implicit_legs.begin(),
                    warp.route.implicit_legs.begin() + i);
                next.hybrid_profile = warp.route.hybrid_profile;
            }

            next.legs.insert(next.legs.begin(), warp.route.legs.begin(), warp.route.legs.begin() + i);
            next.beacon_ids.insert(next.beacon_ids.begin(), warp.route.beacon_ids.begin(),
                warp.route.beacon_ids.begin() + i);
            next.node_ids.insert(next.node_ids.begin(), warp.route.node_ids.begin(), warp.route.node_ids.begin() + i);
            warp.route = std::move(next);
            warp.issue = WarpIssue::None;
            warp.state = WarpState::Preparing;
            reset_timer();
            return;
        }
        const auto gate = edge ? edge->gate_id : 0;
        if (gate && std::any_of(spacecraft_list.begin(), spacecraft_list.end(), [&](const auto& other) {
            return other.id != ship.id && other.warp_drive.reserved_gate == gate;
        })) {
            warp.issue = WarpIssue::WaitingGate;
            return;
        }
        if (quote->metrics.duration == 0
            || quote->metrics.duration > std::numeric_limits<SimTick>::max() - sim_tick
            || warp_transit_sequence == std::numeric_limits<std::uint64_t>::max()) {
            throw std::overflow_error("invalid transit deadline or token");
        }
        scheduler.schedule(sim_tick, sim_tick + quote->metrics.duration,
                           ScheduledKind::TransitExit, ship.id, warp_transit_sequence + 1);
        warp.issue = WarpIssue::None;
        warp.reserved_gate = gate;
        warp.transit_ticks = quote->metrics.duration;
        warp.admitted_tick = sim_tick;
        warp.transit_id = ++warp_transit_sequence;
        warp.transit_duration = static_cast<double>(quote->metrics.duration) / travel::ticks_per_second;
        ship.fuel_mass -= quote->metrics.use.fuel_kg;
        ship.warp_energy_j -= quote->metrics.use.energy_j;
        warp.state = WarpState::Transit;
        reset_timer();
        return;
    }

    if (warp.state == WarpState::Exiting
        && ready(warp.exit_duration)) {
        warp.state = WarpState::Cooldown;
        reset_timer();
        return;
    }

    if (warp.state == WarpState::Cooldown
        && ready(warp.cooldown_duration)) {
        if (warp.current_route_index + 1 < warp.route.beacon_ids.size()) {
            warp.state = WarpState::Preparing;
            reset_timer();
            return;
        }

        warp = {};
    }
}

// Переносит корабль к следующему маяку маршрута
bool Simulation::execute_warp_segment(Spacecraft& ship) {
    WarpDrive& warp = ship.warp_drive;

    if (warp.current_route_index + 1 >= warp.route.beacon_ids.size()) {
        return false;
    }

    const NavigationBeacon* source = find_beacon(
        warp.route.beacon_ids[warp.current_route_index]
    );
    const NavigationBeacon* target = find_beacon(
        warp.route.beacon_ids[warp.current_route_index + 1]
    );

    if (!source || !target) {
        return false;
    }

    const StarSystem* source_system = find_star_system_for_beacon(source->id);
    const StarSystem* target_system = find_star_system_for_beacon(target->id);
    const Galaxy* source_galaxy = find_galaxy_for_beacon(source->id);
    const Galaxy* target_galaxy = find_galaxy_for_beacon(target->id);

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
    if (!std::isfinite(exit.x) || !std::isfinite(exit.y)
        || std::any_of(target_system->celestial_bodies.begin(), target_system->celestial_bodies.end(),
            [&](const auto& body) {
                return (body.body.position - exit).length() < ship.bounding_radius + body.radius;
            })
        || std::any_of(spacecraft_list.begin(), spacecraft_list.end(), [&](const auto& other) {
            return other.id != ship.id && other.alive() && other.current_system_id == target_system->id
                && other.warp_drive.state != WarpState::Transit
                && (other.body.position - exit).length() < ship.bounding_radius + other.bounding_radius;
        })) return false;

    ship.current_system_id = target_system->id;
    ship.selected_target.reset();

    if (ship.id == active_spacecraft_id) {
        active_star_system_id = target_system->id;
    }

    ship.previous_position = exit;
    ship.body.position = ship.previous_position;
    ship.body.velocity = target->body.velocity + direction * 25.0;
    ship.body.angle = angle_of(direction);
    ship.body.clear_accumulators();
    warp.current_route_index++;

    return true;
}

} // namespace sim
