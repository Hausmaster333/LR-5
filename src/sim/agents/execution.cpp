#include "work_rules.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>
#include <utility>

namespace sim {

using namespace civilian_rules;

bool AgentSimulation::start_segment(std::uint32_t ship, Mission& mission, std::size_t& budget) {
    auto& action = mission.execution.pending->action;
    auto agent = runtime.agents().find(ship);
    const auto* object = simulation.find_spacecraft(ship);
    if (!object || !agent || agent->control.permit().owner != agents::Controller::Agent ||
        mission.execution.next_leg >= action.route.size()) return false;
    if (mission.execution.retired_travel == mission.execution.pending->token) {
        // Старый подлёт может закончиться, но новое плечо этого действия уже не принимается.
        return mission.execution.approach_started &&
            approach_to_beacon(ship, mission, action.route[mission.execution.next_leg].from) == agents::ApproachStatus::Steering;
    }
    if (now < mission.execution.wait_for_weather) return true;
    mission.execution.wait_for_weather = 0;
    std::optional<NavigationView> knowledge;
    const auto view = [&]() -> const NavigationView& {
        if (!knowledge) knowledge.emplace(knowledge_graph(*agent, object->fuel_mass > minimum_fuel(*object)));
        return *knowledge;
    };
    const auto allowed = [&](const agents::NavigationStep& candidate) {
        if (!candidate.edge) {
            if (mission.knowledge.forecasts.empty()) return true;
            const auto* from = simulation.map_system_for_beacon(candidate.from);
            const auto* to = simulation.map_system_for_beacon(candidate.to);
            return from && to && view().free_passage(from->id, to->id);
        }
        const auto policy = mission.knowledge.known_edge_policy.find(candidate.edge->value);
        return (policy == mission.knowledge.known_edge_policy.end() || policy->second.first) &&
            (!mission.knowledge.denied_access.contains(candidate.edge->value) &&
            agent->navigation.route_use(*candidate.edge, now, status_lifetime,
            object->fuel_mass > minimum_fuel(*object)) != agents::RouteUse::Excluded);
    };
    mission.execution.deferred_navigation = false;
    const bool feasible = std::all_of(action.route.begin() + mission.execution.next_leg, action.route.end(), allowed);
    const bool may_attempt = budget && (!mission.execution.route_repair_attempt ||
        mission.execution.route_repair_attempt->second != mission.progress.revision ||
        mission.execution.route_repair_attempt->first < budget);
    if (!feasible || (mission.execution.route_cost_changed && may_attempt)) {
        if (!may_attempt) {
            mission.execution.deferred_navigation = true;
            agent->last_plan_status = search::SearchStatus::BudgetExceeded;
            return true;
        }
        const auto attempt = budget;
        const auto& snapshot = view();
        const travel::Resources resources{object->fuel_mass, object->warp_energy_j};
        auto explicit_budget = mission.assignment.task.free_warp ? budget / 2 : budget;
        const auto mode = mission.assignment.delivery ? RouteCostMode::EarliestArrival : RouteCostMode::Fast;
        // Исполнителю нужен один допустимый остаток, а не все варианты Йена.
        auto alternatives = simulation.preview_known_routes_for_ship(ship, mission.assignment.route_anchor,
            action.target, snapshot, resources, mode, {explicit_budget}, 1, true);
        if (alternatives.expanded > explicit_budget) throw std::logic_error("route repair exceeded budget");
        budget -= alternatives.expanded;
        explicit_budget -= alternatives.expanded;
        auto limited = alternatives.search_status == search::SearchStatus::BudgetExceeded;
        if (alternatives.routes.empty() && explicit_budget &&
            alternatives.search.refusal == RouteRefusal::ResourceLimited &&
            alternatives.search.coverage == RouteCoverage::SampleLimit) {
            alternatives = simulation.preview_known_routes_for_ship(ship, mission.assignment.route_anchor,
                action.target, snapshot, resources, mode, {explicit_budget}, 3, true);
            if (alternatives.expanded > explicit_budget) throw std::logic_error("route fallback exceeded budget");
            budget -= alternatives.expanded;
            limited = limited || alternatives.search_status == search::SearchStatus::BudgetExceeded;
        }
        if (alternatives.routes.empty() && mission.assignment.task.free_warp && budget) {
            alternatives = simulation.preview_known_hybrid_for_ship(ship, mission.assignment.route_anchor,
                action.target, snapshot, resources, *mission.assignment.task.free_warp, {budget});
            if (alternatives.expanded > budget) throw std::logic_error("mixed route repair exceeded budget");
            budget -= alternatives.expanded;
            limited = limited || alternatives.search_status == search::SearchStatus::BudgetExceeded;
        }
        // Сравниваем остаток принятого маршрута с обходом. Прогноз даёт верхнюю границу ожидания.
        const auto& first = action.route[mission.execution.next_leg];
        const auto& reopening_times = mission.knowledge.reopening;
        const auto notice = first.edge ? reopening_times.find(first.edge->value) : reopening_times.end();
        const auto reopening = notice == reopening_times.end() ? 0 : notice->second;
        if (!feasible && reopening > now && !limited) {
            double direct = double(reopening - now) / travel::ticks_per_second;
            for (auto i = mission.execution.next_leg; i < action.route.size(); ++i)
                direct += double(action.route[i].quote.metrics.duration) / travel::ticks_per_second;
            if (alternatives.routes.empty() || direct <= alternatives.routes.front().total_estimated_time) {
                mission.progress.refusal = WarpIssue::Storm;
                mission.execution.deferred_navigation = true;
                mission.execution.wait_for_weather = std::min<travel::Tick>(reopening, now + 3 * status_period);
                return true;
            }
        }
        if (alternatives.routes.empty() || alternatives.routes.front().legs.empty()) {
            if (limited && !feasible) {
                mission.execution.route_repair_attempt = {attempt, mission.progress.revision};
                mission.execution.deferred_navigation = true;
                agent->last_plan_status = search::SearchStatus::BudgetExceeded;
                return true;
            }
            if (!feasible) return false;
        } else {
            const auto& path = alternatives.routes.front();
            mission.execution.weather_detour = reopening > now;
            action.route.clear();
            for (std::size_t index = 0; index < path.legs.size(); ++index) {
                const auto& leg = path.legs[index];
                const auto* implicit = path.implicit_at(index);
                action.route.push_back({path.beacon_ids[index], path.beacon_ids[index + 1],
                    implicit ? std::nullopt : std::optional{leg.edge},
                    implicit ? std::optional{*implicit} : std::nullopt, leg.quote});
            }
            mission.execution.next_leg = 0;
        }
        mission.execution.route_cost_changed = false;
        mission.execution.route_repair_attempt.reset();
    }
    const auto& selected = action.route[mission.execution.next_leg];
    const auto* from = simulation.route_graph().find_node_by_beacon(selected.from);
    const auto* to = simulation.route_graph().find_node_by_beacon(selected.to);
    const auto* beacon = simulation.find_beacon(selected.from);
    const auto* scene = simulation.find_star_system_for_beacon(selected.from);
    if (!from || !to || !beacon || !scene || selected.from != mission.assignment.route_anchor || !allowed(selected)) return false;
    const auto approach = approach_to_beacon(ship, mission, selected.from);
    if (approach == agents::ApproachStatus::Rejected) return false;
    if (approach == agents::ApproachStatus::Steering) return true;
    Route segment;
    segment.success = true;
    segment.cost_mode = selected.free ? RouteCostMode::Balanced :
        mission.assignment.delivery ? RouteCostMode::EarliestArrival : RouteCostMode::Fast;
    segment.node_ids = {from->id, to->id};
    segment.beacon_ids = {selected.from, selected.to};
    segment.legs = {{selected.edge.value_or(graph::EdgeId{std::numeric_limits<std::uint32_t>::max()}),
        {from->id}, {to->id}, selected.quote}};
    if (selected.free) {
        segment.hybrid_profile = mission.assignment.task.free_warp;
        segment.implicit_legs = {selected.free};
    }
    segment.total_estimated_time = static_cast<double>(selected.quote.metrics.duration) / travel::ticks_per_second;
    const auto start = simulation.start_warp_route_for_ship(ship, segment, false);
    if (!start.success) {
        learn_refusal(ship, mission, start.issue);
        if (start.issue != WarpIssue::Storm) return false;
        mission.execution.deferred_navigation = true;
        mission.execution.wait_for_weather = now + status_period;
        return true;
    }
    mission.progress.refusal = WarpIssue::None;
    mission.execution.leg_destination = selected.to;
    return true;
}

agents::ApproachStatus AgentSimulation::approach_to_beacon(std::uint32_t ship, Mission& mission, std::uint32_t target) {
    const auto* object = simulation.find_spacecraft(ship);
    const auto* beacon = simulation.find_beacon(target);
    const auto* scene = simulation.find_star_system_for_beacon(target);
    if (!object || !object->alive() || !beacon || !scene || object->docked() ||
        object->warp_drive.active() || object->current_system_id != scene->id) return agents::ApproachStatus::Rejected;
    const auto offset = beacon->body.position - object->body.position;
    const auto relative_velocity = object->body.velocity - beacon->body.velocity;
    const auto distance = offset.length();
    const auto relative_speed = relative_velocity.length();
    constexpr double arrival_speed = 5.0;
    if (!std::isfinite(distance) || !std::isfinite(relative_speed)) return agents::ApproachStatus::Rejected;
    if (distance > beacon->activation_radius || relative_speed > arrival_speed || mission.execution.approach_started) {
        if (!mission.execution.approach_started) {
            mission.execution.approach_started = now;
            mission.execution.best_approach = distance;
            mission.execution.best_approach_speed = relative_speed;
            mission.execution.last_progress = now;
        }
        if (distance <= beacon->activation_radius && relative_speed + 0.25 < mission.execution.best_approach_speed) {
            mission.execution.best_approach_speed = relative_speed;
            mission.execution.last_progress = now;
        }
        if (distance + 0.25 < mission.execution.best_approach) {
            mission.execution.best_approach = distance;
            mission.execution.last_progress = now;
        }
        const agents::ApproachLimits limits{beacon->activation_radius, beacon->activation_radius + 2000.0,
            35, 3, arrival_speed, minimum_fuel(*object), 120 * 180, 120 * 15};
        const auto decision = agents::civilian_approach({{offset.x, offset.y},
            {relative_velocity.x, relative_velocity.y}, object->fuel_mass,
            now - *mission.execution.approach_started, now - mission.execution.last_progress, true,
            scene->id == object->current_system_id}, limits);
        if (decision.status == agents::ApproachStatus::Rejected) return agents::ApproachStatus::Rejected;
        if (decision.status == agents::ApproachStatus::Steering)
            return simulation.queue_civilian_acceleration(ship, {decision.acceleration.x, decision.acceleration.y}, minimum_fuel(*object))
                ? agents::ApproachStatus::Steering : agents::ApproachStatus::Rejected;
        mission.execution.approach_started.reset();
    }
    return agents::ApproachStatus::Arrived;
}

bool AgentSimulation::request_service(const SpacecraftRead& ship, Mission& mission,
    std::uint32_t station, agents::ServiceKind kind) {
    auto* service = find_service(station);
    if (!service || mission.execution.service_ticket ||
        next_service_ticket == std::numeric_limits<std::uint64_t>::max()) return false;
    if (!simulation.station_access_for_ship(ship.id, station)) {
        const auto seen = mission.knowledge.known_services.find(station);
        if (seen == mission.knowledge.known_services.end() || seen->second.available != std::pair{false, false}) {
            mission.knowledge.known_services.insert_or_assign(station, ServiceNotice{{false, false}, now});
            ++mission.progress.revision;
        }
        return false;
    }
    // Стоимость подлёта проверяем до резервирования услуги. При недостатке
    // топлива сохраняем орбиту, не разгоняемся до исчерпания баков.
    if (!ship.docked()) {
        const auto solution = simulation.docking_solution_for(ship, station);
        if (solution.has_port && !solution.can_dock) {
            const double speed = std::min(harbor_speed, solution.distance * .22);
            const double delta_v = 2 * speed + solution.relative_speed;
            if (ship.fuel_mass < maneuver_fuel(ship, delta_v)) return false;
        }
    }
    const auto is_fuel = kind == agents::ServiceKind::Refuel;
    const auto current = is_fuel ? ship.fuel_mass : ship.hit_points;
    const auto maximum = is_fuel ? ship.maximum_fuel_mass : ship.maximum_hit_points;
    const auto desired = whole(maximum - current);
    const auto safe = is_fuel ? minimum_fuel(ship) : maximum * 0.2;
    const auto minimum = std::max<std::uint64_t>(1, whole(std::ceil(safe - current)));
    if (!desired || desired < minimum) return false;
    const auto ticket = ++next_service_ticket;
    constexpr auto duration = 120U * status_period;
    const auto deadline = now > std::numeric_limits<std::uint64_t>::max() - duration
        ? std::numeric_limits<std::uint64_t>::max() : now + duration;
    if (!service->enqueue({ticket, ship.id, kind, minimum, desired, deadline})) return false;
    mission.execution.service_ticket = ticket;
    mission.execution.reserved_station = station;
    mission.execution.reserved_kind = kind;
    return true;
}

void AgentSimulation::release_service(Mission& mission) {
    auto& execution = mission.execution;
    if (!execution.service_ticket) return;
    auto& service = station_service(execution.reserved_station);
    service.cancel(execution.service_ticket);
    service.acknowledge(execution.service_ticket);
    execution.service_ticket = 0;
    execution.reserved_station = 0;
}

bool AgentSimulation::cancel_service(std::uint32_t ship) {
    if (!current_session()) return false;
    const auto found = missions.find(ship);
    if (!found || !found->execution.service_ticket) return false;
    auto mission = *found;
    const auto success = station_service(mission.execution.reserved_station).cancel(mission.execution.service_ticket);
    if (success) {
        simulation.cancel_docking_assist(ship);
        if (mission.execution.pending) report(ship, mission, agents::ActionOutcome::Cancelled);
        release_service(mission);
        ++mission.progress.revision;
    }
    return success;
}

void AgentSimulation::report(std::uint32_t ship, Mission& mission, agents::ActionOutcome result) {
    if (!mission.execution.pending) return;
    const auto kind = mission.execution.pending->action.kind;
    if (kind == agents::ActionKind::Load || kind == agents::ActionKind::Deliver) {
        if (result != agents::ActionOutcome::Succeeded) {
            simulation.cancel_docking_assist(ship);
            const auto* actor = simulation.find_spacecraft(ship);
            const auto agent = runtime.agents().find(ship);
            if (actor && actor->docking && agent && agent->control.permit().owner == agents::Controller::Agent &&
                (mission.execution.cargo_phase == CargoPhase::Docked ||
                 mission.execution.cargo_phase == CargoPhase::Docking))
                simulation.try_toggle_docking_for_ship(ship, actor->docking->station_id);
        }
        mission.execution.cargo_phase = CargoPhase::None;
        mission.execution.contact_ticks = 0;
    }
    if (kind == agents::ActionKind::Dock) mission.execution.cargo_phase = CargoPhase::None;
    runtime.confirm(ship, mission.execution.pending->token, result);
    auto& log = mission.execution.log;
    if (!log.empty() && !log.back().outcome) log.back().outcome = result;
    const bool retain_ticket = mission.execution.pending->action.kind == agents::ActionKind::Dock &&
        result == agents::ActionOutcome::Succeeded;
    mission.execution.wait_for_weather = 0;
    mission.execution.weather_detour = false;
    mission.execution.pending.reset();
    mission.execution.action_permit.reset();
    mission.execution.retired_travel.reset();
    if (!retain_ticket) release_service(mission);
    mission.execution.next_leg = 0;
    mission.execution.leg_destination = 0;
    mission.execution.approach_started.reset();
    mission.execution.deferred_navigation = false;
    mission.execution.route_cost_changed = false;
    mission.execution.route_repair_attempt.reset();
    if (result == agents::ActionOutcome::Succeeded) ++mission.progress.revision;
}

void AgentSimulation::apply_pending(std::uint32_t ship, Mission& mission) {
    using agents::ActionKind;
    using agents::ActionOutcome;
    if (mission.assignment.task.service) {
        const auto& task = *mission.assignment.task.service;
        apply_service_action(ship, task.client, ship, mission, mission.execution.pending->action.kind);
        return;
    }
    const auto* object = simulation.find_spacecraft(ship);
    const auto action = mission.execution.pending->action.kind;
    const auto target = mission.execution.pending->action.target;
    if (!object || !object->alive()) {
        if (auto* service = find_service(target); service && mission.execution.service_ticket) {
            service->cancel(mission.execution.service_ticket);
        }
        report(ship, mission, ActionOutcome::Rejected);
        return;
    }
    switch (action) {
        case ActionKind::Load:
        case ActionKind::Deliver: {
            const auto agent = runtime.agents().find(ship);
            if (!agent || !mission.execution.action_permit ||
                !agent->control.allows(*mission.execution.action_permit)) {
                report(ship, mission, ActionOutcome::Cancelled);
                return;
            }
            if (auto result = transfer_order(*object, mission, mission.execution.pending->action))
                report(ship, mission, *result);
            return;
        }
        case ActionKind::Approach:
            return; // Продолжается после наблюдений в continue_accepted.
        case ActionKind::Travel:
            if (object->warp_drive.active() || mission.execution.approach_started || mission.execution.deferred_navigation) return;
            if (object->warp_drive.execution.issue == WarpIssue::Storm && mission.execution.leg_destination) {
                learn_refusal(ship, mission, WarpIssue::Storm);
                mission.execution.leg_destination = 0;
                mission.execution.deferred_navigation = true;
                mission.execution.wait_for_weather = now + status_period;
                return;
            }
            if (object->warp_drive.execution.issue != WarpIssue::None || !mission.execution.leg_destination) {
                learn_refusal(ship, mission, object->warp_drive.execution.issue);
                report(ship, mission, ActionOutcome::Rejected);
                return;
            }
            mission.assignment.route_anchor = mission.execution.leg_destination;
            ++mission.execution.next_leg;
            if (mission.assignment.route_anchor == target) {
                report(ship, mission, ActionOutcome::Succeeded);
            } else if (const auto agent = runtime.agents().find(ship); agent && agent->plan.replan_requested()) {
                // Уже завершённый сегмент сохраняем; следующий становится новым решением.
                report(ship, mission, ActionOutcome::Rejected);
            } else {
                mission.execution.leg_destination = 0;
            }
            return;
        case ActionKind::Dock: {
            const auto agent = runtime.agents().find(ship);
            if (!agent || !mission.execution.action_permit || !agent->control.allows(*mission.execution.action_permit)) {
                simulation.cancel_docking_assist(ship);
                report(ship, mission, ActionOutcome::Cancelled);
                return;
            }
            if (!simulation.station_access_for_ship(ship, target) &&
                (!object->docking || object->docking->station_id != target)) {
                station_service(target).cancel(mission.execution.service_ticket);
                simulation.cancel_docking_assist(ship);
                report(ship, mission, ActionOutcome::Rejected);
                return;
            }
            const auto outcome = station_service(target).result(mission.execution.service_ticket);
            if (!outcome || outcome->status == agents::ServiceStatus::Unavailable ||
                outcome->status == agents::ServiceStatus::Cancelled) {
                simulation.cancel_docking_assist(ship);
                report(ship, mission, ActionOutcome::Rejected);
            } else if (object->docking && object->docking->station_id == target) {
                report(ship, mission, ActionOutcome::Succeeded);
            } else if (outcome->status == agents::ServiceStatus::Reserved && !object->docking_assist &&
                       simulation.suitable_port_free(ship, target)) {
                const auto* station = simulation.find_docking_host(target);
                if (!station || !station->operational()) {
                    report(ship, mission, ActionOutcome::Rejected);
                } else if (approach_to_station(*object, mission, target, 0, 0) == agents::ApproachStatus::Rejected) {
                    report(ship, mission, ActionOutcome::Rejected);
                }
            }
            return;
        }
        case ActionKind::Refuel:
        case ActionKind::Repair:
            apply_service_action(ship, ship, target, mission, action);
            return;
        default:
            report(ship, mission, ActionOutcome::Rejected);
    }
}

void AgentSimulation::continue_accepted(std::size_t& remaining) {
    for (const auto ship : work_ids) {
        if (collision_alerts.contains(ship)) continue;
        const auto found = missions.find(ship);
        if (!found) continue;
        auto mission = *found;
        if (mission.execution.pending && mission.execution.pending->action.kind == agents::ActionKind::Approach) {
            const auto agent = runtime.agents().find(ship);
            const auto outcome = agent && agent->control.permit().owner == agents::Controller::Agent
                ? approach_to_beacon(ship, mission, mission.execution.pending->action.target) : agents::ApproachStatus::Rejected;
            if (outcome != agents::ApproachStatus::Steering)
                report(ship, mission, outcome == agents::ApproachStatus::Arrived ?
                    agents::ActionOutcome::Succeeded : agents::ActionOutcome::Rejected);
        }
        if (mission.execution.pending && mission.execution.pending->action.kind == agents::ActionKind::Travel &&
            !mission.execution.leg_destination && !start_segment(ship, mission, remaining)) {
            report(ship, mission, agents::ActionOutcome::Rejected);
        }
    }
}

std::optional<agents::ActionOutcome> AgentSimulation::execute(const agents::AgentCommand& command) {
    using agents::ActionOutcome;
    const auto agent = runtime.agents().find(command.ship);
    if (!agent || !agent->control.allows(command.permit)) return ActionOutcome::Rejected;
    auto mission = missions.at(command.ship);
    const auto& action = command.issued.action;
    if (mission.execution.pending) return ActionOutcome::Rejected;
    // Мгновенные действия успевают завершиться до публикации состояния на границе тика.
    const auto result = apply_action(command, mission, agent->goal);
    if (schedule.record_history) {
        auto& log = mission.execution.log;
        constexpr std::size_t limit = 8;
        if (log.size() == limit) log.erase(log.begin());
        log.push_back({now, action.target, action.kind, result});
    }
    return result;
}

std::optional<agents::ActionOutcome> AgentSimulation::apply_action(const agents::AgentCommand& command,
        Mission& mission, std::optional<std::uint32_t> goal) {
    using agents::ActionKind;
    using agents::ActionOutcome;
    const auto& action = command.issued.action;
    if (!supports_action(command.ship, action.kind)) return ActionOutcome::Rejected;
    if (mission.assignment.task.service) {
        const auto& task = *mission.assignment.task.service;
        const auto* client = simulation.find_spacecraft(task.client);
        if (action.target != task.client || action.kind != service_action(task.kind) ||
            !client || !service_client_ready(command.ship, task) ||
            !request_service(*client, mission, command.ship, task.kind)) return ActionOutcome::Rejected;
        mission.execution.action_permit = command.permit;
        mission.execution.pending = command.issued;
        return std::nullopt;
    }
    const auto* ship = simulation.find_spacecraft(command.ship);
    if (!ship || !ship->alive() || ship->warp_drive.active()) return ActionOutcome::Rejected;
    switch (action.kind) {
        case ActionKind::RequestSupply:
        case ActionKind::CommissionMining:
        case ActionKind::OfferCargo:
            return ActionOutcome::Rejected;
        case ActionKind::Approach: {
            mission.execution.pending = command.issued;
            const auto result = approach_to_beacon(command.ship, mission, action.target);
            if (result == agents::ApproachStatus::Steering) return std::nullopt;
            mission.execution.pending.reset();
            mission.execution.approach_started.reset();
            return result == agents::ApproachStatus::Arrived ? ActionOutcome::Succeeded : ActionOutcome::Rejected;
        }
        case ActionKind::Travel: {
            mission.execution.pending = command.issued;
            std::size_t no_new_search = 0;
            if (!start_segment(command.ship, mission, no_new_search)) {
                mission.execution.pending.reset();
                mission.execution.approach_started.reset();
                return ActionOutcome::Rejected;
            }
            return std::nullopt;
        }
        case ActionKind::Dock: {
            const auto point = service_beacons.find(action.target);
            const auto* station = simulation.find_docking_host(action.target);
            const auto kind = action.variant ? agents::ServiceKind::Repair : agents::ServiceKind::Refuel;
            if (point == service_beacons.end() || !station || ship->docked() ||
                !in_beacon_zone(*ship, point->second) ||
                station->current_system_id != ship->current_system_id ||
                !simulation.suitable_port_exists(command.ship, action.target) ||
                !request_service(*ship, mission, action.target, kind)) return ActionOutcome::Rejected;
            mission.execution.action_permit = command.permit;
            mission.execution.pending = command.issued;
            return std::nullopt;
        }
        case ActionKind::Undock:
            if (!ship->docked()) return ActionOutcome::Rejected;
            return simulation.try_toggle_docking_for_ship(command.ship, action.target).success
                ? ActionOutcome::Succeeded : ActionOutcome::Rejected;
        case ActionKind::Refuel:
        case ActionKind::Repair: {
            if (!ship->docking || ship->docking->station_id != action.target) return ActionOutcome::Rejected;
            const auto kind = action.kind == ActionKind::Refuel ? agents::ServiceKind::Refuel
                : agents::ServiceKind::Repair;
            if (mission.execution.service_ticket && (mission.execution.reserved_station != action.target ||
                mission.execution.reserved_kind != kind)) release_service(mission);
            if (!mission.execution.service_ticket && !request_service(*ship, mission, action.target, kind))
                return ActionOutcome::Rejected;
            mission.execution.pending = command.issued;
            return std::nullopt;
        }
        case ActionKind::Load:
        case ActionKind::Deliver:
        case ActionKind::Arrive:
        case ActionKind::Survey: {
            const auto work = goal ? work_effect(mission.assignment.task, *goal, delivery_loaded(command.ship, mission)) : std::nullopt;
            if (mission.progress.work_retired || !work || work->action != action.kind || work->point != action.target ||
                !at_work_point(*ship, mission, action.target)) return ActionOutcome::Rejected;
            if (action.kind == ActionKind::Survey &&
                (mission.knowledge.observation != agents::ObservationStatus::Valid ||
                 std::ranges::find(mission.knowledge.blocked_objectives, action.target) != mission.knowledge.blocked_objectives.end()))
                return ActionOutcome::Rejected;
            if (action.kind != ActionKind::Load &&
                std::ranges::find(mission.progress.visited, action.target) != mission.progress.visited.end()) return ActionOutcome::Rejected;
            if (action.kind != ActionKind::Load) mission.progress.visited.reserve(mission.progress.visited.size() + 1);
            if (action.kind == ActionKind::Survey || action.kind == ActionKind::Arrive) {
                if (action.kind == ActionKind::Survey) completed_surveys.push_back(ship->id);
                mission.progress.visited.push_back(action.target);
                ++mission.progress.revision;
                return ActionOutcome::Succeeded;
            }
            if (mission.assignment.delivery) {
                auto outcome = transfer_order(*ship, mission, action);
                if (!outcome) {
                    mission.execution.action_permit = command.permit;
                    mission.execution.pending = command.issued;
                } else if (*outcome == ActionOutcome::Succeeded) ++mission.progress.revision;
                return outcome;
            }
            auto& world = simulation.world_entities();
            const auto entity = world.resolve(command.ship);
            auto* hold = world.try_get<CargoManifest>(entity);
            if (!hold) return ActionOutcome::Rejected;
            if (action.kind == ActionKind::Load) {
                if (hold->cargo_task || world.get<AssemblyResources>(entity).totals.cargo_lots ||
                    !simulation.assign_cargo_amount(ship->id, 1)) return ActionOutcome::Rejected;
                hold->cargo_task = mission.assignment.task.id;
            } else {
                mission.progress.visited.push_back(action.target);
                clear_cargo(ship->id);
            }
            ++mission.progress.revision;
            return ActionOutcome::Succeeded;
        }
    }
    return ActionOutcome::Rejected;
}

bool AgentSimulation::supports_action(std::uint32_t actor, agents::ActionKind action) const {
    using agents::ActionKind;
    const auto& world = std::as_const(simulation).world_entities();
    const auto entity = world.resolve(actor);
    if (!world.try_get<Kinematics>(entity) || !world.try_get<Location>(entity)) return false;
    const auto* control = world.try_get<FlightControl>(entity);
    const bool connector = control != nullptr;
    const auto* equipment = world.try_get<Propulsion>(entity);
    const auto* resources = world.try_get<AssemblyResources>(entity);
    const bool fueled = resources && !resources->tanks.empty();
    switch (action) {
        case ActionKind::RequestSupply:
        case ActionKind::CommissionMining:
        case ActionKind::OfferCargo:
            return false;
        case ActionKind::Travel:
            return world.try_get<ModuleIndex<WarpDriveSettings>>(entity) && fueled;
        case ActionKind::Approach:
            return equipment && !equipment->engines.empty() && fueled;
        case ActionKind::Dock:
        case ActionKind::Undock:
            return connector;
        case ActionKind::Load:
        case ActionKind::Deliver:
            return resources && !resources->holds.empty();
        case ActionKind::Arrive:
            return world.try_get<FlightControl>(entity) != nullptr;
        case ActionKind::Survey:
            if (const auto* coverage = world.try_get<SensorCoverage>(entity)) return coverage->radar_range > 0;
            return false;
        case ActionKind::Refuel:
            return find_service(actor) || (connector && fueled);
        case ActionKind::Repair:
            return find_service(actor) || (connector && world.try_get<Health>(entity));
    }
    return false;
}

bool AgentSimulation::service_client_ready(std::uint32_t station, const StationServiceTask& task) const {
    const auto* service = find_service(station);
    const auto* client = simulation.find_spacecraft(task.client);
    if (!service || !service->service_available(task.kind) || !client || !client->physically_present() ||
        !client->docking || client->docking->station_id != station ||
        !simulation.station_access_for_ship(task.client, station)) return false;
    const bool fuel = task.kind == agents::ServiceKind::Refuel;
    return fuel ? whole(client->maximum_fuel_mass - client->fuel_mass) > 0
                : whole(client->maximum_hit_points - client->hit_points) > 0;
}

void AgentSimulation::apply_service_action(std::uint32_t actor, std::uint32_t client, std::uint32_t station,
    Mission& mission, agents::ActionKind action) {
    using agents::ActionKind;
    using agents::ActionOutcome;
    auto* service = find_service(station);
    const auto outcome = service ? service->result(mission.execution.service_ticket) : std::nullopt;
    if (!outcome || outcome->status == agents::ServiceStatus::Unavailable ||
        outcome->status == agents::ServiceStatus::Cancelled) {
        report(actor, mission, ActionOutcome::Rejected);
        return;
    }
    const auto agent = runtime.agents().find(actor);
    if (mission.execution.action_permit && (!agent || !agent->control.allows(*mission.execution.action_permit))) {
        report(actor, mission, ActionOutcome::Rejected);
        return;
    }
    if (outcome->status != agents::ServiceStatus::Reserved) return;
    const auto* target = simulation.find_spacecraft(client);
    if (!supports_action(actor, action) || !target || !target->physically_present() ||
        !target->docking || target->docking->station_id != station ||
        !simulation.station_access_for_ship(client, station)) {
        report(actor, mission, ActionOutcome::Rejected);
        return;
    }
    if (mission.assignment.task.service) mission.progress.visited.reserve(mission.progress.visited.size() + 1);
    const bool refuel = action == ActionKind::Refuel;
    const auto room = refuel ? whole(target->maximum_fuel_mass - target->fuel_mass)
                             : whole(target->maximum_hit_points - target->hit_points);
    const auto amount = service->complete(mission.execution.service_ticket, client, now, room);
    const auto full = amount ? simulation.apply_station_service(client, station, refuel, *amount)
        : std::nullopt;
    if (!full) {
        report(actor, mission, ActionOutcome::Rejected);
        return;
    }
    if (mission.assignment.task.service) mission.progress.visited.push_back(client);
    else if (!*full && agent) agent->plan.request_replan();
    report(actor, mission, ActionOutcome::Succeeded);
}


}
