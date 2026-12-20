#include "agent_work_rules.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>
#include <utility>

namespace sim {

using namespace civilian_rules;

bool AgentSimulation::in_beacon_zone(const Spacecraft& ship, std::uint32_t id) const {
    const auto* point = simulation.find_beacon(id);
    const auto* scene = simulation.find_star_system_for_beacon(id);
    return point && scene && ship.physically_present_in(scene->id) &&
        (ship.body.position - point->body.position).length() <= point->activation_radius;
}

bool AgentSimulation::at_work_point(const Spacecraft& ship, const Mission& mission, std::uint32_t id) const {
    if (!ship.alive() || ship.warp_drive.active()) return false;
    if (in_beacon_zone(ship, id)) return true;
    if (mission.delivery || mission.task.role != agents::Role::Cargo || !ship.docking) return false;
    const auto point = service_points.find(ship.docking->station_id);
    const auto* station = simulation.find_station(ship.docking->station_id);
    return station && station->current_system_id == ship.current_system_id &&
        point != service_points.end() && point->second.beacon == id;
}

bool AgentSimulation::critical_for_service(const Spacecraft& ship) noexcept {
    return ship.fuel_mass < reserve_fuel || ship.hit_points < ship.maximum_hit_points * 0.2;
}

agents::PlanningInput AgentSimulation::evaluate(const agents::AgentRecord& agent,
                                                const agents::OwnState& observed) const {
    const auto& mission = missions.at(agent.ship);
    const auto* ship = simulation.find_spacecraft(agent.ship);
    const bool critical = critical_for_service(*ship);
    const bool maintenance = observed.fuel_kg < 2.0 * reserve_fuel ||
        observed.integrity < ship->maximum_hit_points * 0.5;
    agents::PlanningInput result{mission.revision,
        critical ? agents::NeedLevel::Critical : agents::NeedLevel::Normal, {}};
    if (mission.task.role == agents::Role::Cargo) {
        result.goals.push_back({normal_goal, agents::NeedLevel::Normal, 20, !mission.work_retired && !complete(agent.ship) && mission.logistics_access.value_or(true)});
    } else {
        for (std::size_t i = 0; i < mission.task.objectives.size(); ++i) {
            const auto point = mission.task.objectives[i];
            const bool available = mission.observation == agents::ObservationStatus::Valid &&
                std::ranges::find(mission.visited, point) == mission.visited.end() &&
                std::ranges::find(mission.blocked_objectives, point) == mission.blocked_objectives.end();
            const auto utility = point == mission.route_anchor ? 30 : 20 - static_cast<int>(i);
            result.goals.push_back({scout_goal_base + static_cast<std::uint32_t>(i),
                agents::NeedLevel::Normal, utility, available});
        }
    }
    const bool need_repair = observed.integrity < ship->maximum_hit_points * 0.5;
    const bool service_known_possible = std::ranges::any_of(service_points, [&](const auto& entry) {
        const auto status = mission.known_services.find(entry.first);
        return status == mission.known_services.end() || now - status->second.observed_at > status_lifetime ||
            (need_repair ? status->second.available.second : status->second.available.first);
    });
    result.goals.push_back({service_goal,
        critical ? agents::NeedLevel::Critical : agents::NeedLevel::Normal,
        critical ? 100 : 25, (critical || maintenance) && service_known_possible});
    return result;
}

agents::PlannerOutcome AgentSimulation::plan(const agents::AgentRecord& agent,
    const agents::OwnState& observed, std::uint32_t goal, std::size_t limit) const {
    const auto& mission = missions.at(agent.ship);
    const auto* ship = simulation.find_spacecraft(agent.ship);
    const auto snapshot = knowledge_graph(agent, observed.fuel_kg > reserve_fuel);
    const bool repairing = observed.integrity < ship->maximum_hit_points * 0.5;
    const auto goal_fact = goal == service_goal ? serviced :
        mission.task.role == agents::Role::Cargo ? delivered : surveyed;
    struct Budget {
        std::size_t remaining;
        bool cut{};
    } budget{limit};
    struct Exhausted {};
    const auto navigation_allowance = [&] {
        // Найденный Travel ещё нужно раскрыть как состояние GOAP и проверить
        // предметный эффект. Альтернативы не могут израсходовать этот остаток.
        constexpr std::size_t completion_reserve = 2;
        return budget.remaining > completion_reserve ? budget.remaining - completion_reserve : 0;
    };
    const auto charge = [&](const RoutePreviewResult& preview) {
        if (preview.expanded > budget.remaining) throw std::logic_error("nested navigation exceeded budget");
        budget.remaining -= preview.expanded;
        budget.cut = budget.cut || preview.search_status == search::SearchStatus::BudgetExceeded;
    };
    const search::SearchObserver<std::uint64_t> observer{&budget, [](void* context, const auto& event) {
        if (event.kind != search::SearchEventKind::Expanded) return;
        auto& ledger = *static_cast<Budget*>(context);
        if (!ledger.remaining) throw Exhausted{};
        --ledger.remaining;
    }};
    auto candidates = [&](agents::PlanningState state) {
        using agents::ActionKind;
        std::vector<agents::PlanningTransition> result;
        const auto add = [&](agents::PlanningState next, ActionKind kind, auto id, std::uint64_t price) {
            result.push_back({next, {kind, static_cast<std::uint32_t>(id), 0}, price});
        };
        const auto work = work_effect(mission.task, goal, (state.facts & loaded) != 0);
        if (work && work->point == state.location && (state.facts & on_site)) {
            // Эффект на месте не расходует ресурс и не меняет точку или док.
            // После Load обслуживание доступно из того же состояния; не
            // тратим общий бюджет на маршруты до ещё не совершённой погрузки.
            state.facts |= work->effect;
            add(state, work->action, work->point, 1);
            return result;
        }
        std::vector<std::uint32_t> targets;
        for (const auto& [id, service] : service_points) {
            const auto status = mission.known_services.find(id);
            const auto available = status == mission.known_services.end() ||
                now - status->second.observed_at > status_lifetime ||
                (repairing ? status->second.available.second : status->second.available.first);
            if (available && (!work || work->point != service.beacon) &&
                (goal == service_goal || state.fuel < whole(ship->maximum_fuel_mass))) {
                targets.push_back(service.beacon);
            }
            if (state.location != service.beacon || !(state.facts & on_site)) continue;
            if (!(state.facts & docked) && available) {
                auto next = state;
                next.facts |= docked;
                next.service_station = id;
                result.push_back({next, {ActionKind::Dock, id, repairing ? 1U : 0U}, 1});
            } else if (state.service_station == id) {
                auto next = state;
                next.facts |= serviced;
                if (!repairing) next.fuel = whole(ship->maximum_fuel_mass);
                if (available) add(next, repairing ? ActionKind::Repair : ActionKind::Refuel, id, 2);
                next = state;
                next.facts &= ~docked;
                next.service_station = 0;
                add(next, ActionKind::Undock, id, 1);
            }
        }
        std::sort(targets.begin(), targets.end());
        targets.erase(std::unique(targets.begin(), targets.end()), targets.end());
        // Сначала проверяем предметную подцель, затем сервисы в порядке ID.
        if (work) targets.insert(targets.begin(), work->point);
        for (auto target : targets) {
            if (state.location == target) {
                if (!(state.facts & on_site) && !(state.facts & docked) && observed.engines_available &&
                    state.fuel > whole(reserve_fuel)) {
                    const auto* beacon = simulation.find_beacon(target);
                    const auto* scene = simulation.find_star_system_for_beacon(target);
                    if (beacon && scene && observed.scene == scene->id &&
                        std::hypot(observed.position.x - beacon->body.position.x,
                                   observed.position.y - beacon->body.position.y) <= beacon->activation_radius + 2000.0) {
                        auto next = state;
                        next.facts |= on_site;
                        add(next, ActionKind::Approach, target, 1);
                    }
                }
                continue;
            }
            if (state.facts & docked) continue;
            const travel::Resources resources{static_cast<double>(state.fuel), static_cast<double>(state.energy)};
            RoutePreviewResult paths;
            // Утверждённое иерархическое предложение — только подсказка. Каждый EdgeId
            // заново проверяется по знанию агента и входит в общий бюджет GOAP.
            const auto* hint = mission.strategy_route ? &*mission.strategy_route : nullptr;
            if (hint && hint->beacon_ids.front() == state.location && hint->beacon_ids.back() == target &&
                hint->legs.size() <= navigation_allowance()) {
                Route validated = *hint;
                validated.total_cost = 0;
                auto fuel_left = state.fuel;
                auto energy_left = state.energy;
                bool conditional = false;
                bool valid = true;
                for (auto& leg : validated.legs) {
                    --budget.remaining;
                    const auto* edge = snapshot.find_edge(leg.edge);
                    if (!edge || edge->from_node_id != leg.from.value || edge->to_node_id != leg.to.value) {
                        valid = false;
                        break;
                    }
                    const auto quote = travel::TravelModel::estimate(travel_link(*edge),
                        travel_profile(RouteCostMode::EarliestArrival));
                    if (!quote) { valid = false; break; }
                    leg.quote = *quote;
                    validated.total_cost += quote->cost;
                    const auto fuel = whole(travel::conservative_debit(quote->metrics.use).fuel_kg);
                    const auto energy = whole(travel::conservative_debit(quote->metrics.use).energy_j);
                    if (fuel > fuel_left || energy > energy_left) { valid = false; break; }
                    fuel_left -= fuel;
                    energy_left -= energy;
                    conditional = conditional || agent.navigation.route_use(leg.edge, now, status_lifetime, true) ==
                        agents::RouteUse::Conditional;
                }
                if (valid && (!conditional || fuel_left >= whole(reserve_fuel)))
                    paths.routes.push_back(std::move(validated));
            }
            if (paths.routes.empty()) {
                paths = simulation.preview_known_routes_for_ship(agent.ship, state.location,
                    target, snapshot, resources,
                    mission.delivery ? RouteCostMode::EarliestArrival : RouteCostMode::Fast,
                    {mission.task.free_warp ? navigation_allowance() / 2 : navigation_allowance()}, 3, true);
                charge(paths);
            }
            if (mission.task.free_warp && !navigation_allowance()) budget.cut = true;
            if (mission.task.free_warp && navigation_allowance()) {
                auto hybrid = simulation.preview_known_hybrid_for_ship(agent.ship, state.location,
                    target, snapshot, resources, *mission.task.free_warp, {navigation_allowance()});
                charge(hybrid);
                for (auto& path : hybrid.routes) {
                    if (std::ranges::any_of(path.implicit_legs, [](const auto& leg) { return leg.has_value(); })) {
                        paths.routes.push_back(std::move(path));
                    }
                }
            }
            for (const auto& path : paths.routes) {
                auto next = state;
                next.location = target;
                next.facts |= on_site;
                agents::PlannedAction action{ActionKind::Travel, target, 0};
                bool payable = true;
                bool conditional = false;
                for (std::size_t index = 0; index < path.legs.size(); ++index) {
                    const auto& leg = path.legs[index];
                    const auto* implicit = path.implicit_at(index);
                    const auto fuel = whole(travel::conservative_debit(leg.quote.metrics.use).fuel_kg);
                    const auto energy = whole(travel::conservative_debit(leg.quote.metrics.use).energy_j);
                    if (next.fuel < fuel || next.energy < energy) { payable = false; break; }
                    next.fuel -= fuel;
                    next.energy -= energy;
                    conditional = conditional || (!implicit &&
                        agent.navigation.route_use(leg.edge, now, status_lifetime, true) ==
                            agents::RouteUse::Conditional);
                    action.route.push_back({path.beacon_ids[index], path.beacon_ids[index + 1],
                        implicit ? std::nullopt : std::optional{leg.edge},
                        implicit ? std::optional{*implicit} : std::nullopt, leg.quote});
                }
                if (payable && (!conditional || next.fuel >= whole(reserve_fuel))) result.push_back({next, std::move(action), 1U + whole(path.total_cost)});
            }
        }
        return result;
    };
    const auto work = work_effect(mission.task, goal, delivery_loaded(mission));
    const auto actual_point = work && at_work_point(*ship, mission, work->point) ? work->point : mission.route_anchor;
    const auto* bound_service = ship->docking ? simulation.find_station(ship->docking->station_id) : nullptr;
    const auto dock_matches = bound_service && service_points.contains(bound_service->id) &&
        service_points.at(bound_service->id).beacon == actual_point;
    const auto work_present = at_work_point(*ship, mission, actual_point) || (goal == service_goal && dock_matches);
    const auto facts = (delivery_loaded(mission) ? loaded : 0U) | (ship->docked() ? docked : 0U) | (work_present ? on_site : 0U);
    agents::GoapProblem problem({actual_point, mission.task.id, facts,
        whole(observed.fuel_kg), whole(observed.energy_j),
        ship->docking ? ship->docking->station_id : 0U}, {goal_fact, 0}, candidates);
    search::SearchSolver<agents::PlannedAction, agents::GoapProblem::Cost> solver;
    try {
        auto result = mission.task.use_a_star
            ? solver.a_star(problem, [&](auto index) { return problem.is_goal(index) ? 0U : 1U; },
                            {limit}, observer)
            : solver.dijkstra(problem, {limit}, observer);
        if (!result.is_found() && budget.cut) result.status = search::SearchStatus::BudgetExceeded;
        return {result.status, std::move(result.path), limit - budget.remaining};
    } catch (const Exhausted&) {
        return {search::SearchStatus::BudgetExceeded, {}, limit - budget.remaining};
    }
}

}
