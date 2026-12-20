#include "agent_work_rules.hpp"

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
    const auto* object = simulation.find_spacecraft(ship);
    auto unique = task.objectives;
    std::sort(unique.begin(), unique.end());
    if (!object || !object->alive() || !simulation.find_beacon(beacon) || task.objectives.empty() || task.objectives.size() > 64 ||
        std::adjacent_find(unique.begin(), unique.end()) != unique.end() ||
        (task.role == agents::Role::Cargo && (task.objectives.size() != 1 || !simulation.find_beacon(task.pickup))) ||
        std::ranges::any_of(task.objectives, [&](auto id) { return !simulation.find_beacon(id); }) ||
        missions.contains(ship)) {
        return false;
    }
    Mission stored{};
    stored.task = std::move(task);
    stored.route_anchor = beacon;
    const auto role = stored.task.role;
    missions.emplace(ship, std::move(stored));
    try {
        if (!runtime.agents().add(ship, role, object->current_system_id)) {
            missions.erase(ship);
            return false;
        }
        awaken(ship);
    } catch (...) {
        runtime.agents().erase(ship);
        missions.erase(ship);
        throw;
    }
    return true;
}

void AgentSimulation::awaken(std::uint32_t ship) {
    if (!schedule.indexed_wake || !missions.contains(ship)) return;
    awake.insert(ship);
    if (const auto sleeping = sleeps.find(ship); sleeping != sleeps.end()) {
        waking.erase({sleeping->second, ship});
        sleeps.erase(sleeping);
    }
}

bool AgentSimulation::has_live_subscription(const Mission& mission) const {
    return mission.pending &&
        (mission.next_leg + 1 < mission.pending->action.route.size() ||
         std::ranges::any_of(service_points, [&](const auto& entry) {
             return entry.second.beacon == mission.pending->action.target;
         }));
}

void AgentSimulation::index_next(std::uint32_t id, SimTick tick) {
    if (!schedule.indexed_wake) return;
    const auto* agent = runtime.agents().find(id);
    const auto* ship = simulation.find_spacecraft(id);
    if (!agent || !ship) {
        awake.erase(id);
        return;
    }
    const auto& mission = missions.at(id);
    if (agent->control.permit().owner != agents::Controller::Agent || mission.service_ticket) return;
    // Подписки и действующий сервис пока остаются в консервативном фазовом режиме.
    const auto remainder = status_period - tick % status_period;
    if (tick > std::numeric_limits<SimTick>::max() - remainder) return;
    auto due = tick + remainder;
    if (in_warp_space(*ship) && schedule.transit_sleep && !has_live_subscription(mission)) {
        const auto arrival = ship->warp_drive.admitted_tick + ship->warp_drive.transit_ticks;
        if (arrival <= tick) return;
        due = std::min(due, arrival);
    } else if (simulation.coasting(id) && complete(id) && !mission.pending && schedule.aggregate_interval) {
        const auto interval = schedule.aggregate_interval;
        const auto phase = id % interval;
        const auto now_phase = tick % interval;
        const auto offset = phase > now_phase ? phase - now_phase : interval - (now_phase - phase);
        if (offset <= std::numeric_limits<SimTick>::max() - tick) due = std::min(due, tick + offset);
    } else return;
    waking.insert({due, id});
    sleeps.emplace(id, due);
    awake.erase(id);
}

bool AgentSimulation::add_service(CivilianService service) {
    if (!current_session()) return false;
    const auto* station = simulation.find_station(service.station);
    const auto* scene = simulation.find_star_system_for_beacon(service.beacon);
    if (!station || !scene || station->current_system_id != scene->id ||
        service_points.contains(service.station)) {
        return false;
    }
    service_points.emplace(service.station, service);
    try {
        services.try_emplace(service.station, service.fuel, service.repairs);
    } catch (...) {
        service_points.erase(service.station);
        throw;
    }
    return true;
}

bool AgentSimulation::set_service_enabled(std::uint32_t station, agents::ServiceKind kind, bool enabled) {
    if (!current_session()) return false;
    const auto found = services.find(station);
    if (found == services.end()) return false;
    found->second.set_enabled(kind, enabled);
    return true;
}

void AgentSimulation::tick(std::uint64_t step) {
    require_current_session();
    if (step < now || (stepped && step == now)) return;
    work_ids.clear();
    if (schedule.indexed_wake) {
        for (const auto id : simulation.coast_promotions()) awaken(id);
        while (!waking.empty() && waking.begin()->first <= step) {
            const auto id = waking.begin()->second;
            waking.erase(waking.begin());
            sleeps.erase(id);
            awaken(id);
        }
        work_ids.assign(awake.begin(), awake.end());
        schedule_stats.deferred += sleeps.size();
        schedule_stats.selected += work_ids.size();
        runtime.tick(step, *this, std::span<const std::uint32_t>(work_ids));
    } else {
        for (const auto& [id, mission] : missions) work_ids.push_back(id);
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
    const auto* agent = runtime.agents().find(ship);
    if (!agent) return std::nullopt;
    return CivilianAgentView{agent->role, agent->control.permit(), agent->goal};
}

std::optional<CivilianInspection> AgentSimulation::inspection(std::uint32_t ship) const {
    if (!current_session()) return std::nullopt;
    const auto* agent = runtime.agents().find(ship);
    if (!agent) return std::nullopt;
    const auto& mission = missions.at(ship);
    return CivilianInspection{ship, mission.task.role, mission.task.id, agent->goal,
        agent->control.permit().owner, agent->plan.progress(), agent->goal_status, agent->last_plan_status,
        mission.pending ? std::optional{mission.pending->action.kind} : std::nullopt,
        mission.contacts.size(), mission.visited.size(), mission.refusal, mission.observation};
}

bool AgentSimulation::complete(std::uint32_t ship) const {
    if (!current_session()) return false;
    const auto found = missions.find(ship);
    return found != missions.end() &&
        found->second.visited.size() == found->second.task.objectives.size();
}

std::vector<std::uint32_t> AgentSimulation::visited(std::uint32_t ship) const {
    if (!current_session()) return {};
    const auto found = missions.find(ship);
    return found == missions.end() ? std::vector<std::uint32_t>{} : found->second.visited;
}

CivilianDetail AgentSimulation::detail(std::uint32_t id) const {
    const auto* ship = simulation.find_spacecraft(id);
    const auto found = missions.find(id);
    if (!ship || !ship->alive() || found == missions.end()) return CivilianDetail::Detailed;
    const auto& mission = found->second;
    if (in_warp_space(*ship)) return CivilianDetail::EventDriven;
    const auto* agent = runtime.agents().find(id);
    if (!agent || agent->control.permit().owner == agents::Controller::Player) return CivilianDetail::Detailed;
    // Только пришвартованное тело с известной точной позой порта.
    // Близкий физический интерес, сервис и все текущие заявки остаются детальными.
    if ((ship->docked() || simulation.coasting(id)) && !ship->warp_drive.active() && !ship->docking_assist &&
        !mission.pending && !mission.service_ticket &&
        ship->current_system_id != simulation.active_star_system_id_value() &&
        ship->fuel_mass >= 2.0 * reserve_fuel && ship->hit_points >= ship->maximum_hit_points * 0.5) {
        return CivilianDetail::Aggregate;
    }
    return CivilianDetail::Detailed;
}

bool AgentSimulation::decision_due(const agents::AgentRecord& agent, std::uint64_t tick) {
    const auto level = detail(agent.ship);
    const auto player = agent.control.permit().owner == agents::Controller::Player;
    simulation.pin_coast_detail(agent.ship, player);
    const bool boundary = tick % status_period == 0;
    bool due = true;
    if (!player && level == CivilianDetail::Aggregate && schedule.aggregate_interval) {
        due = boundary || tick % schedule.aggregate_interval == agent.ship % schedule.aggregate_interval;
    } else if (!player && level == CivilianDetail::EventDriven && schedule.transit_sleep && !boundary) {
        const auto& mission = missions.at(agent.ship);
        const auto* record = simulation.find_spacecraft(agent.ship);
        const bool observation_changed = agent.scene.has_value() || !record || !record->alive();
        // Следующий сегмент и сервисная станция подписаны на срочные обновления.
        const bool has_continuation = has_live_subscription(mission);
        due = observation_changed || has_continuation;
    }
    if (const auto found = missions.find(agent.ship); found != missions.end()) {
        auto& mission = found->second;
        const auto epoch = agent.control.permit().epoch;
        if (mission.last_detail != level || mission.observed_controller_epoch != epoch) due = true;
        if (due) {
            mission.last_detail = level;
            mission.observed_controller_epoch = epoch;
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
        const auto* agent = runtime.agents().find(ship);
        if (!agent || !agent->control.allows(command.permit) ||
            command.permit.owner != agents::Controller::Player) continue;
        if (command.travel) {
            const auto response = simulation.start_warp_route_for_ship(ship, *command.travel);
            missions.at(ship).refusal = response.issue;
        } else {
            const auto response = simulation.try_toggle_docking_for_ship(ship);
            if (!response.success) missions.at(ship).refusal = WarpIssue::ShipUnavailable;
        }
    }
    player_commands.clear();
    apply_strategy_commands();
    frame.reset();
    occupied_gates.clear();
    if (!work_ids.empty()) for (const auto& ship : simulation.spacecrafts()) {
        if (ship.warp_drive.reserved_gate) occupied_gates.insert(ship.warp_drive.reserved_gate);
    }
    // Отказ освобождает очередь и резерв до следующего распределения порта.
    for (const auto ship : work_ids) {
        auto& mission = missions.at(ship);
        if (mission.service_ticket && !simulation.station_access_for_ship(ship, mission.reserved_station)) {
            mission.known_services.insert_or_assign(mission.reserved_station, ServiceNotice{{false, false}, now});
            cancel_service(ship);
        }
    }
    for (auto& [station, service] : services) {
        service.advance(now, [&](const agents::ServiceRequest& request) {
            const auto* ship = simulation.find_spacecraft(request.ship);
            return ship && ship->alive() && simulation.station_access_for_ship(request.ship, station) &&
                ((ship->docking && ship->docking->station_id == station) ||
                 simulation.suitable_port_free(request.ship, station));
        });
    }
    for (const auto ship : work_ids) {
        auto& mission = missions.at(ship);
        if (mission.pending) {
            apply_pending(ship, mission);
        } else if (mission.service_ticket) {
            const auto status = services.at(mission.reserved_station).result(mission.service_ticket);
            if (!status || (status->status != agents::ServiceStatus::Queued &&
                            status->status != agents::ServiceStatus::Reserved)) {
                mission.service_ticket = 0;
                mission.reserved_station = 0;
                ++mission.revision;
            }
        }
    }
}

bool AgentSimulation::request_control(std::uint32_t ship, agents::Controller owner) {
    require_current_session();
    auto* agent = runtime.agents().find(ship);
    if (!agent) return false;
    agent->control.request_handoff(owner);
    awaken(ship);
    return true;
}

WarpCommandResult AgentSimulation::manual_travel(std::uint32_t ship, agents::ControlPermit permit,
    const Route& route) {
    require_current_session();
    const auto* agent = runtime.agents().find(ship);
    if (!agent || permit.owner != agents::Controller::Player || !agent->control.allows(permit)) {
        return {false, "Команда не от текущего владельца управления"};
    }
    player_commands.insert_or_assign(ship, PlayerCommand{permit, route});
    return {true, {}};
}

bool AgentSimulation::manual_docking(std::uint32_t ship, agents::ControlPermit permit) {
    require_current_session();
    const auto* agent = runtime.agents().find(ship);
    if (!agent || !agent->control.allows(permit) || permit.owner != agents::Controller::Player) return false;
    player_commands.insert_or_assign(ship, PlayerCommand{permit, std::nullopt});
    return true;
}

}
