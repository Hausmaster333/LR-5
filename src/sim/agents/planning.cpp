#include "work_rules.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>
#include <utility>

namespace sim {

using namespace civilian_rules;

bool AgentSimulation::in_beacon_zone(const FlightRead& ship, std::uint32_t id) const {
    const auto* point = simulation.find_beacon(id);
    const auto* scene = simulation.find_star_system_for_beacon(id);
    return point && scene && ship.physically_present_in(scene->id) &&
        (ship.body.position - point->body.position).length() <= point->activation_radius;
}

bool AgentSimulation::at_work_point(const FlightRead& ship, const Mission& mission, std::uint32_t id) const {
    if (!ship.alive() || ship.warp_drive.active()) return false;
    if (in_beacon_zone(ship, id)) return true;
    if (mission.assignment.delivery || mission.assignment.task.role != agents::Role::Cargo || !ship.docking) return false;
    const auto point = service_beacons.find(ship.docking->station_id);
    const auto* station = simulation.find_docking_host(ship.docking->station_id);
    return station && station->current_system_id == ship.current_system_id &&
        point != service_beacons.end() && point->second == id;
}

bool AgentSimulation::critical_for_service(const SpacecraftRead& ship) noexcept {
    return assess_needs(ship).mandatory;
}

agents::PlanningInput AgentSimulation::evaluate(const agents::AgentRead& agent,
                                                const agents::OwnState& observed) const {
    const auto mission = missions.at(agent.ship);
    if (mission.assignment.task.service) {
        const auto& task = *mission.assignment.task.service;
        const bool available = observed.scene && mission.knowledge.readiness &&
            !mission.knowledge.readiness->present_points.empty() && !complete(agent.ship) &&
            supports_action(agent.ship, service_action(task.kind));
        return {mission.progress.revision, agents::NeedLevel::Normal,
            {{service_goal, agents::NeedLevel::Normal, 20, available}}};
    }
    const auto* ship = simulation.find_spacecraft(agent.ship);
    const auto need = assess_needs(*ship, mission.execution.service_ticket != 0);
    const bool critical = need.mandatory;
    const bool maintenance = need.kind == CrewNeed::Fuel || need.kind == CrewNeed::Repair;
    agents::PlanningInput result{mission.progress.revision,
        critical ? agents::NeedLevel::Service : agents::NeedLevel::Normal, {}};
    if (mission.assignment.task.role == agents::Role::Cargo) {
        result.goals.push_back({normal_goal, agents::NeedLevel::Normal, 20, !mission.free() && mission.assignment.logistics_access.value_or(true)});
    } else {
        for (std::size_t i = 0; i < mission.assignment.task.objectives.size(); ++i) {
            const auto point = mission.assignment.task.objectives[i];
            const bool available = mission.knowledge.observation == agents::ObservationStatus::Valid &&
                std::ranges::find(mission.progress.visited, point) == mission.progress.visited.end() &&
                std::ranges::find(mission.knowledge.blocked_objectives, point) == mission.knowledge.blocked_objectives.end();
            const auto utility = point == mission.assignment.route_anchor ? 30 : 20 - static_cast<int>(i);
            result.goals.push_back({scout_goal_base + static_cast<std::uint32_t>(i),
                agents::NeedLevel::Normal, utility, available});
        }
    }
    if (!maintenance) return result;
    const bool need_repair = need.kind == CrewNeed::Repair;
    const bool service_known_possible = std::ranges::any_of(service_beacons, [&](const auto& entry) {
        const auto status = mission.knowledge.known_services.find(entry.first);
        return status == mission.knowledge.known_services.end() || now - status->second.observed_at > status_lifetime ||
            (need_repair ? status->second.available.second : status->second.available.first);
    });
    result.goals.push_back({service_goal,
        critical ? agents::NeedLevel::Service : agents::NeedLevel::Normal,
        critical ? 100 : 25, (critical || maintenance) && service_known_possible});
    return result;
}

agents::PlannerOutcome AgentSimulation::plan(const agents::AgentRead& agent,
    const agents::OwnState& observed, std::uint32_t goal, std::size_t limit) const {
    const auto mission = missions.at(agent.ship);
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
    const auto solve = [&](agents::PlanningState initial, std::uint64_t objective,
                           agents::GoapProblem::Enumerate available) -> agents::PlannerOutcome {
        agents::GoapProblem problem(initial, {objective, 0},
            [&, available = std::move(available)](agents::PlanningState state) {
                auto transitions = available(state);
                std::erase_if(transitions, [&](const auto& step) {
                    return !supports_action(agent.ship, step.action.kind);
                });
                return transitions;
            });
        search::SearchSolver<agents::PlannedAction, agents::GoapProblem::Cost> solver;
        try {
            auto result = mission.assignment.task.use_a_star
                ? solver.a_star(problem, [&](auto index) { return problem.is_goal(index) ? 0U : 1U; },
                                {limit}, observer)
                : solver.dijkstra(problem, {limit}, observer);
            if (!result.is_found() && budget.cut) result.status = search::SearchStatus::BudgetExceeded;
            return {result.status, std::move(result.path), limit - budget.remaining};
        } catch (const Exhausted&) {
            return {search::SearchStatus::BudgetExceeded, {}, limit - budget.remaining};
        }
    };

    if (mission.assignment.task.service) {
        const auto& task = *mission.assignment.task.service;
        const bool available = observed.scene && mission.knowledge.readiness &&
            !mission.knowledge.readiness->present_points.empty() && !complete(agent.ship);
        return solve({mission.assignment.route_anchor, mission.assignment.task.id, 0U}, serviced,
            [&](agents::PlanningState state) -> std::vector<agents::PlanningTransition> {
                if (!available || goal != service_goal) return {};
                state.facts |= serviced;
                return {{state, {service_action(task.kind), task.client, 0}, 1}};
            });
    }
    const auto* ship = simulation.find_spacecraft(agent.ship);
    const auto snapshot = knowledge_graph(agent, observed.fuel_kg > minimum_fuel(*ship));
    const bool repairing = assess_needs(*ship, mission.execution.service_ticket != 0).kind == CrewNeed::Repair;
    const auto goal_fact = goal == service_goal ? serviced :
        mission.assignment.task.role == agents::Role::Cargo ? delivered : surveyed;
    auto candidates = [&](agents::PlanningState state) {
        using agents::ActionKind;
        std::vector<agents::PlanningTransition> result;
        const auto add = [&](agents::PlanningState next, ActionKind kind, auto id, std::uint64_t price) {
            result.push_back({next, {kind, static_cast<std::uint32_t>(id), 0}, price});
        };
        const auto work = work_effect(mission.assignment.task, goal, (state.facts & loaded) != 0);
        if (mission.assignment.delivery && work && (state.facts & docked)) {
            const auto& order = *logistics.get(*mission.assignment.delivery);
            const auto depot = work->action == ActionKind::Load ? order.source : order.destination;
            if (state.service_station != depots().at(depot).station || work->point != state.location) {
                auto next = state;
                next.facts &= ~docked;
                next.service_station = 0;
                add(next, ActionKind::Undock, state.service_station, 1);
                return result;
            }
        }
        if (work && work->point == state.location && (state.facts & on_site)) {
            // GOAP работает с узлами маршрута. Исполнитель подтверждает эффект
            // только после сближения и грузовой операции на физическом носителе.
            if (mission.assignment.delivery) {
                state.facts &= ~docked;
                state.service_station = 0;
            }
            state.facts |= work->effect;
            add(state, work->action, work->point, 1);
            return result;
        }
        std::vector<std::uint32_t> targets;
        // Не расширяем каждый рабочий узел всеми доками галактики.
        if (goal == service_goal || (state.facts & docked) ||
            state.fuel < whole(2 * reserve_fuel)) {
            for (const auto& [id, beacon] : service_beacons) {
                const auto status = mission.knowledge.known_services.find(id);
                const auto available = status == mission.knowledge.known_services.end() ||
                    now - status->second.observed_at > status_lifetime ||
                    (repairing ? status->second.available.second : status->second.available.first);
                if (available && (!work || work->point != beacon) &&
                    (goal == service_goal || state.fuel < whole(ship->maximum_fuel_mass))) {
                    targets.push_back(beacon);
                }
                if (state.location != beacon || !(state.facts & on_site)) continue;
                if (!(state.facts & docked) && available) {
                    auto next = state;
                    next.facts |= docked;
                    next.service_station = id;
                    result.push_back({next, {ActionKind::Dock, id, repairing ? 1U : 0U}, 1});
                } else if (state.service_station == id) {
                    auto next = state;
                    next.facts |= serviced;
                    if (!repairing) {
                        const auto capacity = whole(ship->maximum_fuel_mass);
                        next.fuel += std::min(capacity - std::min(capacity, state.fuel),
                            station_service(id).remaining(agents::ServiceKind::Refuel));
                    }
                    if (available) add(next, repairing ? ActionKind::Repair : ActionKind::Refuel, id, 2);
                    next = state;
                    next.facts &= ~docked;
                    next.service_station = 0;
                    add(next, ActionKind::Undock, id, 1);
                }
            }
        }
        // Ближайший доступный сервис не требует поиска пути на другие станции.
        if (goal == service_goal && std::ranges::find(targets, state.location) != targets.end())
            targets = {state.location};
        std::sort(targets.begin(), targets.end());
        targets.erase(std::unique(targets.begin(), targets.end()), targets.end());
        // Сначала проверяем предметную подцель, затем сервисы в порядке ID.
        if (work) targets.insert(targets.begin(), work->point);
        for (auto target : targets) {
            if (state.location == target) {
                if (!(state.facts & on_site) && !(state.facts & docked) && observed.engines_available &&
                    state.fuel > whole(minimum_fuel(*ship))) {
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
            const auto& routes = mission.assignment.strategy_routes;
            const auto hint = std::ranges::find_if(routes, [&](const auto& route) {
                return !route.beacon_ids.empty() && route.beacon_ids.front() == state.location &&
                    route.beacon_ids.back() == target;
            });
            if (hint != routes.end() && hint->legs.size() <= navigation_allowance()) {
                Route validated = *hint;
                validated.total_cost = 0;
                auto fuel_left = state.fuel;
                auto energy_left = state.energy;
                bool conditional = false;
                bool valid = true;
                for (auto& leg : validated.legs) {
                    --budget.remaining;
                    const auto* edge = snapshot.network.find_edge(leg.edge);
                    if (!edge || edge->from_node_id != leg.from.value || edge->to_node_id != leg.to.value) {
                        valid = false;
                        break;
                    }
                    const auto link = snapshot.link(*edge);
                    if (!link) { valid = false; break; }
                    const auto quote = travel::TravelModel::estimate(*link,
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
                if (valid && (!conditional || fuel_left >= whole(minimum_fuel(*ship))))
                    paths.routes.push_back(std::move(validated));
            }
            if (paths.routes.empty()) {
                paths = simulation.preview_known_routes_for_ship(agent.ship, state.location,
                    target, snapshot, resources,
                    mission.assignment.delivery ? RouteCostMode::EarliestArrival : RouteCostMode::Fast,
                    {mission.assignment.task.free_warp ? navigation_allowance() / 2 : navigation_allowance()}, 3, true);
                charge(paths);
            }
            if (mission.assignment.task.free_warp && !navigation_allowance()) budget.cut = true;
            if (mission.assignment.task.free_warp && navigation_allowance()) {
                auto hybrid = simulation.preview_known_hybrid_for_ship(agent.ship, state.location,
                    target, snapshot, resources, *mission.assignment.task.free_warp, {navigation_allowance()});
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
                if (payable && (!conditional || next.fuel >= whole(minimum_fuel(*ship)))) result.push_back({next, std::move(action), 1U + whole(path.total_cost)});
            }
        }
        return result;
    };
    const auto work = work_effect(mission.assignment.task, goal, delivery_loaded(agent.ship, mission));
    const auto actual_point = work && at_work_point(*ship, mission, work->point) ? work->point : mission.assignment.route_anchor;
    const auto* bound_service = ship->docking ? simulation.find_docking_host(ship->docking->station_id) : nullptr;
    const auto dock_matches = bound_service && service_beacons.contains(bound_service->id) &&
        service_beacons.at(bound_service->id) == actual_point;
    const auto work_present = at_work_point(*ship, mission, actual_point) || (goal == service_goal && dock_matches);
    const auto facts = (delivery_loaded(agent.ship, mission) ? loaded : 0U) | (ship->docked() ? docked : 0U) | (work_present ? on_site : 0U);
    return solve({actual_point, mission.assignment.task.id, facts,
        whole(observed.fuel_kg), whole(observed.energy_j),
        ship->docking ? ship->docking->station_id : 0U}, goal_fact, candidates);

}

}
