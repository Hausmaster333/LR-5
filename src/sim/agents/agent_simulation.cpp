#include "work_rules.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>
#include <utility>

namespace sim {

using namespace civilian_rules;

void AgentSimulation::require_current_session() const {
    if (!current_session()) throw std::logic_error("agent controller belongs to a previous simulation session");
}

bool AgentSimulation::assign(std::uint32_t ship, CivilianTask task, std::uint32_t beacon) {
    require_current_session();
    const auto& world = std::as_const(simulation).world_entities();
    const auto actor = world.resolve(ship);
    const auto* address = world.try_get<Location>(actor);
    if (!address) return false;
    const auto* health = world.try_get<Health>(actor);
    if (health && health->hit_points <= 0) return false;
    const auto system = static_cast<std::uint32_t>(SystemAddress<true>{*address, world});
    const auto* scene = simulation.find_star_system_for_beacon(beacon);
    if (!scene) return false;
    const auto controlled = [&](ecs::Entity entity) {
        return world.try_get<FlightControl>(entity) != nullptr;
    };
    if (task.reposition && (task.role != agents::Role::Cargo ||
        task.objectives.size() != 1 || task.pickup != task.objectives.front())) return false;
    if (task.role == agents::Role::Service) {
        if (!task.service || !find_service(ship) || !world.try_get<DockingPorts>(actor)
            || !controlled(world.resolve(task.service->client)) || task.service->client == ship
            || system != scene->id || !task.objectives.empty()) return false;
    } else {
        auto unique = task.objectives;
        std::sort(unique.begin(), unique.end());
        if (!controlled(actor) || !health || task.service ||
            task.objectives.empty() || task.objectives.size() > 64 ||
            std::adjacent_find(unique.begin(), unique.end()) != unique.end() ||
            (task.role == agents::Role::Cargo && (task.objectives.size() != 1 || !simulation.find_beacon(task.pickup))) ||
            std::ranges::any_of(task.objectives, [&](auto id) { return !simulation.find_beacon(id); })) return false;
    }
    WorkAssignment stored{};
    stored.task = std::move(task);
    stored.route_anchor = beacon;
    const auto role = stored.task.role;
    if (const auto previous = missions.find(ship)) {
        auto agent = runtime.agents().find(ship);
        if (!agent || agent->role != role || !complete(ship) || previous->execution.pending || previous->execution.service_ticket
            || previous->assignment.delivery || logistics.busy(ship) || agent->control.permit().owner != agents::Controller::Agent) {
            return false;
        }
        check_dispatch_fault(DispatchStage::Wake);
        awaken(ship);
        missions.replace(ship, std::move(stored));
        agent->plan.reset();
        agent->goal.reset();
        agent->retry = {};
        agent->last_plan_status.reset();
        return true;
    }
    missions.emplace(ship, std::move(stored));
    try {
        check_dispatch_fault(DispatchStage::Roster);
        if (!runtime.agents().add(ship, role, system)) {
            missions.erase(ship);
            return false;
        }
        check_dispatch_fault(DispatchStage::Wake);
        if (schedule.indexed_wake && role == agents::Role::Scout && schedule.scout_interval && !stepped) {
            const auto phase = ship % std::min(schedule.scout_interval, status_period);
            wake_index.defer(ship, phase);
        } else {
            awaken(ship);
        }
    } catch (...) {
        runtime.agents().erase(ship);
        missions.erase(ship);
        throw;
    }
    return true;
}

void AgentSimulation::awaken(std::uint32_t ship) {
    if (!schedule.indexed_wake) return;
    const auto mission = missions.find(ship);
    if (!mission) return;
    wake_index.awaken(ship);
    // Внеплановое событие требует наблюдения даже между опросами агрегированного агента.
    mission->progress.last_detail.reset();
}

bool AgentSimulation::has_live_subscription(const Mission& mission) const {
    return mission.execution.pending &&
        (mission.execution.next_leg + 1 < mission.execution.pending->action.route.size() ||
         std::ranges::any_of(service_beacons, [&](const auto& entry) {
             return entry.second == mission.execution.pending->action.target;
         }));
}

travel::Tick AgentSimulation::status_phase(const agents::AgentRead& agent) const {
    return schedule.indexed_wake && schedule.scout_interval && agent.role == agents::Role::Scout
        ? agent.ship % status_period : 0;
}

void AgentSimulation::index_next(std::uint32_t id, SimTick tick) {
    if (!schedule.indexed_wake) return;
    const auto agent = runtime.agents().find(id);
    const auto* ship = simulation.find_spacecraft(id);
    if (!agent) {
        wake_index.erase(id);
        return;
    }
    if (!ship) return;
    const auto mission = missions.at(id);
    if (agent->control.permit().owner != agents::Controller::Agent || mission.execution.service_ticket) return;
    // Подписки и действующий сервис пока остаются в консервативном фазовом режиме.
    const auto remainder = status_period - (tick % status_period + status_period - status_phase(*agent)) % status_period;
    if (tick > std::numeric_limits<SimTick>::max() - remainder) return;
    auto due = tick + remainder;
    if (in_warp_space(*ship) && schedule.transit_sleep && !has_live_subscription(mission)) {
        const auto arrival = ship->warp_drive.execution.admitted_tick + ship->warp_drive.execution.transit_ticks;
        if (arrival <= tick) return;
        due = std::min(due, arrival);
    } else if (schedule.scout_interval && agent->role == agents::Role::Scout &&
               !in_warp_space(*ship) && !has_live_subscription(mission) &&
               !mission.execution.approach_started && !mission.execution.deferred_navigation && !ship->docking_assist &&
               (!mission.execution.pending || (mission.execution.pending->action.kind == agents::ActionKind::Travel &&
                ship->warp_drive.active())) && ship->alive() && !critical_for_service(*ship)) {
        // После разведки остаётся только штатный опрос состояния. События будят раньше.
        const bool idle = schedule.idle_scout_sleep && !agent->goal && !mission.execution.pending &&
            !mission.assignment.delivery && !mission.execution.reserved_station && !ship->warp_drive.active() &&
            !mission.assignment.task.objectives.empty() && mission.progress.visited.size() == mission.assignment.task.objectives.size() &&
            !needs_maintenance(ship->fuel_mass, ship->hit_points, ship->maximum_hit_points);
        const auto interval = idle ? status_period : std::min(schedule.scout_interval, status_period);
        const auto offset = interval - (tick % interval + interval - id % interval) % interval;
        if (offset <= std::numeric_limits<SimTick>::max() - tick) due = std::min(due, tick + offset);
    } else if (simulation.coasting(id) && complete(id) && !mission.execution.pending && schedule.aggregate_interval) {
        const auto interval = schedule.aggregate_interval;
        const auto phase = id % interval;
        const auto now_phase = tick % interval;
        const auto offset = phase > now_phase ? phase - now_phase : interval - (now_phase - phase);
        if (offset <= std::numeric_limits<SimTick>::max() - tick) due = std::min(due, tick + offset);
    } else return;
    wake_index.defer(id, due);
}

bool AgentSimulation::add_service(CivilianService service) {
    if (!current_session()) return false;
    const auto* station = simulation.find_docking_host(service.station);
    const auto* scene = simulation.find_star_system_for_beacon(service.beacon);
    if (!station || !station->operational() || !scene || station->current_system_id != scene->id ||
        service_beacons.contains(service.station)) {
        return false;
    }
    service_beacons.emplace(service.station, service.beacon);
    try {
        auto& world = simulation.world_entities();
        world.emplace<StationServices>(world.resolve(service.station),
            service.fuel, service.repairs);
    } catch (...) {
        service_beacons.erase(service.station);
        throw;
    }
    return true;
}

bool AgentSimulation::set_service_enabled(std::uint32_t station, agents::ServiceKind kind, bool enabled) {
    if (!current_session()) return false;
    auto* service = find_service(station);
    if (!service) return false;
    service->set_enabled(kind, enabled);
    return true;
}

void AgentSimulation::tick(std::uint64_t step) {
    if (session_owned) throw std::logic_error("Frontier owns this agent clock");
    advance(step);
}

void AgentSimulation::advance(std::uint64_t step) {
    require_current_session();
    if (step < now || (stepped && step == now)) return;
    completed_surveys.clear();
    work_ids.clear();
    if (schedule.indexed_wake) {
        for (const auto id : simulation.coast_promotions()) awaken(id);
        wake_index.activate_due(step);
        wake_index.copy_ready(work_ids);
        schedule_stats.deferred += wake_index.deferred();
        schedule_stats.selected += work_ids.size();
        runtime.tick(step, *this, std::span<const std::uint32_t>(work_ids));
    } else {
        for (const auto& [id, entity] : missions.index()) work_ids.push_back(id);
        schedule_stats.selected += work_ids.size();
        runtime.tick(step, *this);
    }
    stepped = true;
    for (const auto ship : work_ids) {
        index_next(ship, step);
        const auto snapshot = inspection(ship);
        const auto prior = last_logged.find(ship);
        if (!snapshot || (prior != last_logged.end() && prior->second == *snapshot)) continue;
        last_logged.insert_or_assign(ship, *snapshot);
        journal.push_back({step, *snapshot});
        if (journal.size() > 2048) journal.pop_front();
    }
}

std::optional<CivilianAgentView> AgentSimulation::inspect(std::uint32_t ship) const noexcept {
    if (!current_session()) return std::nullopt;
    const auto agent = runtime.agents().find(ship);
    if (!agent) return std::nullopt;
    return CivilianAgentView{agent->role, agent->control.permit(), agent->goal};
}

std::optional<CivilianInspection> AgentSimulation::inspection(std::uint32_t ship) const {
    if (!current_session()) return std::nullopt;
    const auto agent = runtime.agents().find(ship);
    if (!agent) return std::nullopt;
    const auto mission = missions.at(ship);
    return CivilianInspection{ship, mission.assignment.task.role, mission.assignment.task.id, agent->goal,
        agent->control.permit().owner, agent->plan.progress(), agent->goal_status, agent->last_plan_status,
        mission.execution.pending ? std::optional{mission.execution.pending->action.kind} : std::nullopt,
        mission.knowledge.contact_count, mission.progress.visited.size(), mission.progress.refusal, mission.knowledge.observation};
}

std::vector<agents::ActionKind> AgentSimulation::remaining_plan(std::uint32_t ship) const {
    std::vector<agents::ActionKind> actions;
    if (!current_session()) return actions;
    if (const auto agent = runtime.agents().find(ship)) {
        while (const auto action = agent->plan.remaining_action(actions.size())) actions.push_back(*action);
    }
    return actions;
}

bool AgentSimulation::complete(std::uint32_t ship) const {
    if (!current_session()) return false;
    const auto found = missions.find(ship);
    return found.has_value() && (found->assignment.task.service ? !found->progress.visited.empty()
        : found->progress.visited.size() == found->assignment.task.objectives.size());
}

std::vector<std::uint32_t> AgentSimulation::visited(std::uint32_t ship) const {
    if (!current_session()) return {};
    const auto found = missions.find(ship);
    return !found ? std::vector<std::uint32_t>{} : found->progress.visited;
}

CivilianDetail AgentSimulation::detail(std::uint32_t id) const {
    if (!current_session()) return CivilianDetail::Detailed;
    const auto* ship = simulation.find_spacecraft(id);
    const auto found = missions.find(id);
    if (!ship || !ship->alive() || !found) return CivilianDetail::Detailed;
    const auto mission = *found;
    if (in_warp_space(*ship)) return CivilianDetail::EventDriven;
    const auto agent = runtime.agents().find(id);
    if (!agent || agent->control.permit().owner == agents::Controller::Player) return CivilianDetail::Detailed;
    // Только пришвартованное тело с известной точной позой порта.
    // Близкий физический интерес, сервис и все текущие заявки остаются детальными.
    if ((ship->docked() || simulation.coasting(id)) && !ship->warp_drive.active() && !ship->docking_assist &&
        !mission.execution.pending && !mission.execution.service_ticket &&
        ship->current_system_id != simulation.active_star_system_id_value() &&
        !needs_maintenance(ship->fuel_mass, ship->hit_points, ship->maximum_hit_points)) {
        return CivilianDetail::Aggregate;
    }
    return CivilianDetail::Detailed;
}

bool AgentSimulation::decision_due(const agents::AgentRead& agent, std::uint64_t tick) {
    const auto level = detail(agent.ship);
    const auto player = agent.control.permit().owner == agents::Controller::Player;
    simulation.pin_coast_detail(agent.ship, player);
    const bool boundary = tick % status_period == status_phase(agent);
    bool due = true;
    if (!player && level == CivilianDetail::Aggregate && schedule.aggregate_interval) {
        due = boundary || tick % schedule.aggregate_interval == agent.ship % schedule.aggregate_interval;
    } else if (!player && level == CivilianDetail::EventDriven && schedule.transit_sleep && !boundary) {
        const auto mission = missions.at(agent.ship);
        const auto* record = simulation.find_spacecraft(agent.ship);
        const bool observation_changed = agent.scene.has_value() || !record || !record->alive();
        // Следующий сегмент и сервисная станция подписаны на срочные обновления.
        const bool has_continuation = has_live_subscription(mission);
        due = observation_changed || has_continuation;
    }
    if (const auto found = missions.find(agent.ship); found.has_value()) {
        auto mission = *found;
        const auto epoch = agent.control.permit().epoch;
        if (mission.progress.last_detail != level || mission.progress.observed_controller_epoch != epoch) due = true;
        if (due) {
            mission.progress.last_detail = level;
            mission.progress.observed_controller_epoch = epoch;
        }
    }
    if (!due) ++schedule_stats.deferred;
    else if (level != CivilianDetail::Detailed) ++schedule_stats.aggregate;
    else ++schedule_stats.detailed;
    return due;
}

void AgentSimulation::apply_events(std::uint64_t tick) {
    now = tick;
    for (auto& [ship, command] : player_commands) {
        const auto agent = runtime.agents().find(ship);
        if (!agent || !agent->control.allows(command.permit) ||
            command.permit.owner != agents::Controller::Player) continue;
        if (command.travel) {
            const auto response = simulation.start_warp_route_for_ship(ship, *command.travel);
            missions.at(ship).progress.refusal = response.issue;
        } else {
            const auto response = simulation.try_toggle_docking_for_ship(ship);
            if (!response.success) missions.at(ship).progress.refusal = WarpIssue::ShipUnavailable;
        }
    }
    player_commands.clear();
    apply_strategy_commands();
    frame.reset();
    // Отказ освобождает очередь и резерв до следующего распределения порта.
    for (const auto ship : work_ids) {
        auto mission = missions.at(ship);
        const auto client = mission.assignment.task.service ? mission.assignment.task.service->client : ship;
        if (mission.execution.service_ticket && !simulation.station_access_for_ship(client, mission.execution.reserved_station)) {
            mission.knowledge.known_services.insert_or_assign(mission.execution.reserved_station, ServiceNotice{{false, false}, now});
            cancel_service(ship);
        }
    }
    for (const auto& [station, point] : service_beacons) {
        station_service(station).advance(now, [&](const agents::ServiceRequest& request) {
            const auto* ship = simulation.find_spacecraft(request.ship);
            return ship && ship->alive() && simulation.station_access_for_ship(request.ship, station) &&
                ((ship->docking && ship->docking->station_id == station) ||
                 simulation.suitable_port_free(request.ship, station));
        });
    }
    for (const auto ship : work_ids) {
        auto mission = missions.at(ship);
        if (mission.execution.pending) {
            apply_pending(ship, mission);
        } else if (mission.execution.service_ticket) {
            const auto status = station_service(mission.execution.reserved_station).result(mission.execution.service_ticket);
            if (!status || (status->status != agents::ServiceStatus::Queued &&
                            status->status != agents::ServiceStatus::Reserved)) {
                mission.execution.service_ticket = 0;
                mission.execution.reserved_station = 0;
                ++mission.progress.revision;
            }
        }
    }
}

bool AgentSimulation::request_control(std::uint32_t ship, agents::Controller owner) {
    require_current_session();
    auto agent = runtime.agents().find(ship);
    if (!agent) return false;
    agent->control.request_handoff(owner);
    awaken(ship);
    return true;
}

WarpCommandResult AgentSimulation::manual_travel(std::uint32_t ship, agents::ControlPermit permit,
    const Route& route) {
    require_current_session();
    const auto agent = runtime.agents().find(ship);
    if (!simulation.find_spacecraft(ship) || !agent || permit.owner != agents::Controller::Player || !agent->control.allows(permit)) {
        return {false, "Команда не от текущего владельца управления"};
    }
    player_commands.insert_or_assign(ship, PlayerCommand{permit, route});
    return {true, {}};
}

bool AgentSimulation::manual_docking(std::uint32_t ship, agents::ControlPermit permit) {
    require_current_session();
    const auto agent = runtime.agents().find(ship);
    if (!simulation.find_spacecraft(ship) || !agent || !agent->control.allows(permit) || permit.owner != agents::Controller::Player) return false;
    player_commands.insert_or_assign(ship, PlayerCommand{permit, std::nullopt});
    return true;
}

}
