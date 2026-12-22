#include "work_rules.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>
#include <utility>

namespace sim {

using namespace civilian_rules;

bool AgentSimulation::start_segment(std::uint32_t ship, Mission& mission, std::size_t& budget) {
    auto& action = mission.pending->action;
    auto* agent = runtime.agents().find(ship);
    const auto* object = simulation.find_spacecraft(ship);
    if (!object || !agent || agent->control.permit().owner != agents::Controller::Agent ||
        mission.next_leg >= action.route.size()) return false;
    if (mission.retired_travel == mission.pending->token) {
        // Старый подлёт может закончиться, но новое плечо этого действия уже не принимается.
        return mission.approach_started &&
            approach_to_beacon(ship, mission, action.route[mission.next_leg].from) == agents::ApproachStatus::Steering;
    }
    const auto allowed = [&](const agents::NavigationStep& candidate) {
        if (!candidate.edge) return true;
        const auto policy = mission.known_edge_policy.find(candidate.edge->value);
        return (policy == mission.known_edge_policy.end() || policy->second.first) &&
            (!mission.denied_access.contains(candidate.edge->value) &&
            agent->navigation.route_use(*candidate.edge, now, status_lifetime,
            object->fuel_mass > reserve_fuel) != agents::RouteUse::Excluded);
    };
    mission.deferred_navigation = false;
    const bool feasible = std::all_of(action.route.begin() + mission.next_leg, action.route.end(), allowed);
    const bool may_attempt = budget && (!mission.route_repair_attempt ||
        mission.route_repair_attempt->second != mission.revision ||
        mission.route_repair_attempt->first < budget);
    if (!feasible || (mission.route_cost_changed && may_attempt)) {
        if (!may_attempt) {
            mission.deferred_navigation = true;
            agent->last_plan_status = search::SearchStatus::BudgetExceeded;
            return true;
        }
        const auto attempt = budget;
        const auto snapshot = knowledge_graph(*agent, object->fuel_mass > reserve_fuel);
        const travel::Resources resources{object->fuel_mass, object->warp_energy_j};
        auto explicit_budget = mission.task.free_warp ? budget / 2 : budget;
        const auto mode = mission.delivery ? RouteCostMode::EarliestArrival : RouteCostMode::Fast;
        // Исполнителю нужен один допустимый остаток, а не все варианты Йена.
        auto alternatives = simulation.preview_known_routes_for_ship(ship, mission.route_anchor,
            action.target, snapshot, resources, mode, {explicit_budget}, 1, true);
        if (alternatives.expanded > explicit_budget) throw std::logic_error("route repair exceeded budget");
        budget -= alternatives.expanded;
        explicit_budget -= alternatives.expanded;
        auto limited = alternatives.search_status == search::SearchStatus::BudgetExceeded;
        if (alternatives.routes.empty() && explicit_budget &&
            alternatives.search.refusal == RouteRefusal::ResourceLimited &&
            alternatives.search.coverage == RouteCoverage::SampleLimit) {
            alternatives = simulation.preview_known_routes_for_ship(ship, mission.route_anchor,
                action.target, snapshot, resources, mode, {explicit_budget}, 3, true);
            if (alternatives.expanded > explicit_budget) throw std::logic_error("route fallback exceeded budget");
            budget -= alternatives.expanded;
            limited = limited || alternatives.search_status == search::SearchStatus::BudgetExceeded;
        }
        if (alternatives.routes.empty() && mission.task.free_warp && budget) {
            alternatives = simulation.preview_known_hybrid_for_ship(ship, mission.route_anchor,
                action.target, snapshot, resources, *mission.task.free_warp, {budget});
            if (alternatives.expanded > budget) throw std::logic_error("mixed route repair exceeded budget");
            budget -= alternatives.expanded;
            limited = limited || alternatives.search_status == search::SearchStatus::BudgetExceeded;
        }
        if (alternatives.routes.empty() || alternatives.routes.front().legs.empty()) {
            if (limited && !feasible) {
                mission.route_repair_attempt = {attempt, mission.revision};
                mission.deferred_navigation = true;
                agent->last_plan_status = search::SearchStatus::BudgetExceeded;
                return true;
            }
            if (!feasible) return false;
        } else {
            const auto& path = alternatives.routes.front();
            action.route.clear();
            for (std::size_t index = 0; index < path.legs.size(); ++index) {
                const auto& leg = path.legs[index];
                const auto* implicit = path.implicit_at(index);
                action.route.push_back({path.beacon_ids[index], path.beacon_ids[index + 1],
                    implicit ? std::nullopt : std::optional{leg.edge},
                    implicit ? std::optional{*implicit} : std::nullopt, leg.quote});
            }
            mission.next_leg = 0;
        }
        mission.route_cost_changed = false;
        mission.route_repair_attempt.reset();
    }
    const auto& selected = action.route[mission.next_leg];
    const auto* from = simulation.route_graph().find_node_by_beacon(selected.from);
    const auto* to = simulation.route_graph().find_node_by_beacon(selected.to);
    const auto* beacon = simulation.find_beacon(selected.from);
    const auto* scene = simulation.find_star_system_for_beacon(selected.from);
    if (!from || !to || !beacon || !scene || selected.from != mission.route_anchor || !allowed(selected)) return false;
    const auto approach = approach_to_beacon(ship, mission, selected.from);
    if (approach == agents::ApproachStatus::Rejected) return false;
    if (approach == agents::ApproachStatus::Steering) return true;
    Route segment;
    segment.success = true;
    segment.cost_mode = selected.free ? RouteCostMode::Balanced :
        mission.delivery ? RouteCostMode::EarliestArrival : RouteCostMode::Fast;
    segment.node_ids = {from->id, to->id};
    segment.beacon_ids = {selected.from, selected.to};
    segment.legs = {{selected.edge.value_or(graph::EdgeId{std::numeric_limits<std::uint32_t>::max()}),
        {from->id}, {to->id}, selected.quote}};
    if (selected.free) {
        segment.hybrid_profile = mission.task.free_warp;
        segment.implicit_legs = {selected.free};
    }
    segment.total_estimated_time = static_cast<double>(selected.quote.metrics.duration) / travel::ticks_per_second;
    const auto start = simulation.start_warp_route_for_ship(ship, segment, false);
    if (!start.success) {
        learn_refusal(ship, mission, start.issue);
        return false;
    }
    mission.refusal = WarpIssue::None;
    mission.leg_destination = selected.to;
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
    if (distance > beacon->activation_radius || relative_speed > arrival_speed || mission.approach_started) {
        if (!mission.approach_started) {
            mission.approach_started = now;
            mission.best_approach = distance;
            mission.best_approach_speed = relative_speed;
            mission.last_progress = now;
        }
        if (distance <= beacon->activation_radius && relative_speed + 0.25 < mission.best_approach_speed) {
            mission.best_approach_speed = relative_speed;
            mission.last_progress = now;
        }
        if (distance + 0.25 < mission.best_approach) {
            mission.best_approach = distance;
            mission.last_progress = now;
        }
        const agents::ApproachLimits limits{beacon->activation_radius, beacon->activation_radius + 2000.0,
            35, 3, arrival_speed, reserve_fuel, 120 * 180, 120 * 15};
        const auto decision = agents::civilian_approach({{offset.x, offset.y},
            {relative_velocity.x, relative_velocity.y}, object->fuel_mass,
            now - *mission.approach_started, now - mission.last_progress, true,
            scene->id == object->current_system_id}, limits);
        if (decision.status == agents::ApproachStatus::Rejected) return agents::ApproachStatus::Rejected;
        if (decision.status == agents::ApproachStatus::Steering)
            return simulation.queue_civilian_acceleration(ship, {decision.acceleration.x, decision.acceleration.y}, reserve_fuel)
                ? agents::ApproachStatus::Steering : agents::ApproachStatus::Rejected;
        mission.approach_started.reset();
    }
    return agents::ApproachStatus::Arrived;
}

bool AgentSimulation::request_service(const Spacecraft& ship, Mission& mission,
    std::uint32_t station, agents::ServiceKind kind) {
    auto entry = services.find(station);
    if (entry == services.end() || mission.service_ticket ||
        next_service_ticket == std::numeric_limits<std::uint64_t>::max()) return false;
    if (!simulation.station_access_for_ship(ship.id, station)) {
        const auto seen = mission.known_services.find(station);
        if (seen == mission.known_services.end() || seen->second.available != std::pair{false, false}) {
            mission.known_services.insert_or_assign(station, ServiceNotice{{false, false}, now});
            ++mission.revision;
        }
        return false;
    }
    const auto is_fuel = kind == agents::ServiceKind::Refuel;
    const auto current = is_fuel ? ship.fuel_mass : ship.hit_points;
    const auto maximum = is_fuel ? ship.maximum_fuel_mass : ship.maximum_hit_points;
    const auto desired = whole(maximum - current);
    const auto safe = is_fuel ? reserve_fuel : maximum * 0.2;
    const auto minimum = std::max<std::uint64_t>(1, whole(std::ceil(safe - current)));
    if (!desired || desired < minimum) return false;
    const auto ticket = ++next_service_ticket;
    constexpr auto duration = 120U * status_period;
    const auto deadline = now > std::numeric_limits<std::uint64_t>::max() - duration
        ? std::numeric_limits<std::uint64_t>::max() : now + duration;
    if (!entry->second.enqueue({ticket, ship.id, kind, minimum, desired, deadline})) return false;
    mission.service_ticket = ticket;
    mission.reserved_station = station;
    return true;
}

bool AgentSimulation::cancel_service(std::uint32_t ship) {
    if (!current_session()) return false;
    const auto found = missions.find(ship);
    if (found == missions.end() || !found->second.service_ticket) return false;
    auto& mission = found->second;
    const auto success = services.at(mission.reserved_station).cancel(mission.service_ticket);
    if (success) {
        if (auto* object = simulation.find_spacecraft_mutable(ship)) object->docking_assist.reset();
        if (mission.pending) report(ship, mission, agents::ActionOutcome::Cancelled);
        mission.service_ticket = 0;
        mission.reserved_station = 0;
        ++mission.revision;
    }
    return success;
}

void AgentSimulation::report(std::uint32_t ship, Mission& mission, agents::ActionOutcome result) {
    if (!mission.pending) return;
    runtime.confirm(ship, mission.pending->token, result);
    const bool retain_ticket = mission.pending->action.kind == agents::ActionKind::Dock &&
        result == agents::ActionOutcome::Succeeded;
    mission.pending.reset();
    mission.retired_travel.reset();
    if (!retain_ticket && mission.service_ticket) {
        services.at(mission.reserved_station).cancel(mission.service_ticket);
        mission.service_ticket = 0;
        mission.reserved_station = 0;
    }
    mission.next_leg = 0;
    mission.leg_destination = 0;
    mission.approach_started.reset();
    mission.deferred_navigation = false;
    mission.route_cost_changed = false;
    mission.route_repair_attempt.reset();
    if (result == agents::ActionOutcome::Succeeded) ++mission.revision;
}

void AgentSimulation::apply_pending(std::uint32_t ship, Mission& mission) {
    using agents::ActionKind;
    using agents::ActionOutcome;
    auto* object = simulation.find_spacecraft_mutable(ship);
    const auto action = mission.pending->action.kind;
    const auto target = mission.pending->action.target;
    if (!object || !object->alive()) {
        if (const auto service = services.find(target); service != services.end() && mission.service_ticket) {
            service->second.cancel(mission.service_ticket);
        }
        report(ship, mission, ActionOutcome::Rejected);
        return;
    }
    switch (action) {
        case ActionKind::Approach:
            return; // Продолжается после наблюдений в continue_accepted.
        case ActionKind::Travel:
            if (object->warp_drive.active() || mission.approach_started || mission.deferred_navigation) return;
            if (object->warp_drive.issue != WarpIssue::None || !mission.leg_destination) {
                learn_refusal(ship, mission, object->warp_drive.issue);
                report(ship, mission, ActionOutcome::Rejected);
                return;
            }
            mission.route_anchor = mission.leg_destination;
            ++mission.next_leg;
            if (mission.route_anchor == target) {
                report(ship, mission, ActionOutcome::Succeeded);
            } else if (const auto* agent = runtime.agents().find(ship); agent && agent->plan.replan_requested()) {
                // Уже завершённый сегмент сохраняем; следующий становится новым решением.
                report(ship, mission, ActionOutcome::Rejected);
            } else {
                mission.leg_destination = 0;
            }
            return;
        case ActionKind::Dock: {
            if (!simulation.station_access_for_ship(ship, target) &&
                (!object->docking || object->docking->station_id != target)) {
                services.at(target).cancel(mission.service_ticket);
                object->docking_assist.reset();
                report(ship, mission, ActionOutcome::Rejected);
                return;
            }
            const auto outcome = services.at(target).result(mission.service_ticket);
            if (!outcome || outcome->status == agents::ServiceStatus::Unavailable ||
                outcome->status == agents::ServiceStatus::Cancelled) {
                object->docking_assist.reset();
                report(ship, mission, ActionOutcome::Rejected);
            } else if (object->docking && object->docking->station_id == target) {
                report(ship, mission, ActionOutcome::Succeeded);
            } else if (outcome->status == agents::ServiceStatus::Reserved && !object->docking_assist &&
                       simulation.suitable_port_free(ship, target)) {
                const auto attempt = simulation.try_toggle_docking_for_ship(ship, target, true);
                if (!attempt.success) report(ship, mission, ActionOutcome::Rejected);
                else if (object->docked()) report(ship, mission, ActionOutcome::Succeeded);
            }
            return;
        }
        case ActionKind::Refuel:
        case ActionKind::Repair: {
            auto& service = services.at(target);
            const auto outcome = service.result(mission.service_ticket);
            if (!outcome || outcome->status == agents::ServiceStatus::Unavailable ||
                outcome->status == agents::ServiceStatus::Cancelled) {
                report(ship, mission, ActionOutcome::Rejected);
                return;
            }
            if (outcome->status == agents::ServiceStatus::Reserved) {
                if (!simulation.station_access_for_ship(ship, target) || !object->docking || object->docking->station_id != target) {
                    service.cancel(mission.service_ticket);
                    report(ship, mission, ActionOutcome::Rejected);
                    return;
                }
                const auto amount = service.complete(mission.service_ticket, ship, now);
                if (!amount) {
                    report(ship, mission, ActionOutcome::Rejected);
                    return;
                }
                auto& quantity = action == ActionKind::Refuel ? object->fuel_mass : object->hit_points;
                const auto maximum = action == ActionKind::Refuel
                    ? object->maximum_fuel_mass : object->maximum_hit_points;
                quantity = std::min(maximum, quantity + static_cast<double>(*amount));
                if (quantity < maximum) {
                    if (auto* agent = runtime.agents().find(ship)) agent->plan.request_replan();
                }
                report(ship, mission, ActionOutcome::Succeeded);
            }
            return;
        }
        default:
            report(ship, mission, ActionOutcome::Rejected);
    }
}

void AgentSimulation::continue_accepted(std::size_t& remaining) {
    for (const auto ship : work_ids) {
        const auto found = missions.find(ship);
        if (found == missions.end()) continue;
        auto& mission = found->second;
        if (mission.pending && mission.pending->action.kind == agents::ActionKind::Approach) {
            const auto* agent = runtime.agents().find(ship);
            const auto outcome = agent && agent->control.permit().owner == agents::Controller::Agent
                ? approach_to_beacon(ship, mission, mission.pending->action.target) : agents::ApproachStatus::Rejected;
            if (outcome != agents::ApproachStatus::Steering)
                report(ship, mission, outcome == agents::ApproachStatus::Arrived ?
                    agents::ActionOutcome::Succeeded : agents::ActionOutcome::Rejected);
        }
        if (mission.pending && mission.pending->action.kind == agents::ActionKind::Travel &&
            !mission.leg_destination && !start_segment(ship, mission, remaining)) {
            report(ship, mission, agents::ActionOutcome::Rejected);
        }
    }
}

std::optional<agents::ActionOutcome> AgentSimulation::execute(const agents::AgentCommand& command) {
    using agents::ActionKind;
    using agents::ActionOutcome;
    const auto* agent = runtime.agents().find(command.ship);
    auto* ship = simulation.find_spacecraft(command.ship);
    if (!agent || !agent->control.allows(command.permit) || !ship || !ship->alive()) {
        return ActionOutcome::Rejected;
    }
    auto& mission = missions.at(command.ship);
    const auto& action = command.issued.action;
    if (mission.pending || ship->warp_drive.active()) return ActionOutcome::Rejected;
    switch (action.kind) {
        case ActionKind::Approach: {
            mission.pending = command.issued;
            const auto result = approach_to_beacon(command.ship, mission, action.target);
            if (result == agents::ApproachStatus::Steering) return std::nullopt;
            mission.pending.reset();
            mission.approach_started.reset();
            return result == agents::ApproachStatus::Arrived ? ActionOutcome::Succeeded : ActionOutcome::Rejected;
        }
        case ActionKind::Travel: {
            mission.pending = command.issued;
            std::size_t no_new_search = 0;
            if (!start_segment(command.ship, mission, no_new_search)) {
                mission.pending.reset();
                mission.approach_started.reset();
                return ActionOutcome::Rejected;
            }
            return std::nullopt;
        }
        case ActionKind::Dock: {
            const auto point = service_points.find(action.target);
            const auto* station = simulation.find_station(action.target);
            const auto kind = action.variant ? agents::ServiceKind::Repair : agents::ServiceKind::Refuel;
            if (point == service_points.end() || !station || ship->docked() ||
                !in_beacon_zone(*ship, point->second.beacon) ||
                station->current_system_id != ship->current_system_id ||
                !simulation.suitable_port_exists(command.ship, action.target) ||
                (station->body.position - ship->body.position).length() > station->shield_radius + 1200.0 ||
                !request_service(*ship, mission, action.target, kind)) return ActionOutcome::Rejected;
            mission.pending = command.issued;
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
            if (mission.service_ticket ? mission.reserved_station != action.target
                : !request_service(*ship, mission, action.target, kind)) return ActionOutcome::Rejected;
            mission.pending = command.issued;
            return std::nullopt;
        }
        case ActionKind::Load:
        case ActionKind::Deliver:
        case ActionKind::Survey: {
            const auto work = agent->goal ? work_effect(mission.task, *agent->goal, delivery_loaded(mission)) : std::nullopt;
            if (mission.work_retired || !work || work->action != action.kind || work->point != action.target ||
                !at_work_point(*ship, mission, action.target)) return ActionOutcome::Rejected;
            if (action.kind == ActionKind::Survey &&
                (mission.observation != agents::ObservationStatus::Valid ||
                 std::ranges::find(mission.blocked_objectives, action.target) != mission.blocked_objectives.end()))
                return ActionOutcome::Rejected;
            if (action.kind != ActionKind::Load &&
                std::ranges::find(mission.visited, action.target) != mission.visited.end()) return ActionOutcome::Rejected;
            if (action.kind != ActionKind::Load) mission.visited.reserve(mission.visited.size() + 1);
            if (mission.delivery && (!at_depot(*ship, action.target) || !depot_available(ship->id, action.target) ||
                !(action.kind == ActionKind::Load ? logistics.load(*mission.delivery, ship->id, action.target)
                                                : logistics.deliver(*mission.delivery, ship->id, action.target))))
                return ActionOutcome::Rejected;
            const bool ordered = mission.delivery.has_value();
            if (action.kind == ActionKind::Load) {
                if (!ordered) mission.loaded = true;
            } else {
                mission.visited.push_back(action.target);
                if (action.kind == ActionKind::Deliver) {
                    if (ordered) finish_delivery_mission(ship->id, true);
                    else mission.loaded = false;
                }
            }
            ++mission.revision;
            return ActionOutcome::Succeeded;
        }
    }
    return ActionOutcome::Rejected;
}

}
