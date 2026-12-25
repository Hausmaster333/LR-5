#include "sim/agents/agent_simulation.hpp"

#include <algorithm>

namespace sim {

std::optional<AgentSimulation::Mission> AgentSimulation::Missions::find(std::uint32_t actor) const {
    const auto found = actors.find(actor);
    if (found == actors.end()) return std::nullopt;
    auto& world = simulation.world_entities();
    const auto entity = found->second;
    return Mission{
        world.get<WorkAssignment>(entity), world.get<AgentMemory>(entity),
        world.get<WorkProgress>(entity), world.get<WorkExecution>(entity)
    };
}

AgentSimulation::Mission AgentSimulation::Missions::at(std::uint32_t actor) const {
    return find(actor).value();
}

void AgentSimulation::Missions::emplace(std::uint32_t actor, WorkAssignment data) {
    auto& world = simulation.world_entities();
    const auto entity = world.resolve(actor);
    if (!actors.emplace(actor, entity).second) throw std::logic_error("actor already has a task");
    try {
        world.emplace<WorkAssignment>(entity, std::move(data));
        world.emplace<AgentMemory>(entity, AgentMemory{});
        world.emplace<WorkProgress>(entity, WorkProgress{});
        world.emplace<WorkExecution>(entity, WorkExecution{});
    } catch (...) {
        erase(actor);
        throw;
    }
}

void AgentSimulation::Missions::replace(std::uint32_t actor, WorkAssignment data) {
    auto& world = simulation.world_entities();
    const auto entity = actors.at(actor);
    static_assert(std::is_nothrow_move_assignable_v<WorkAssignment>);
    world.get<WorkAssignment>(entity) = std::move(data);
    // Оценка готовности и препятствия относятся к старым целям. Карта, услуги и прогнозы остаются.
    auto& memory = world.get<AgentMemory>(entity);
    memory.readiness.reset();
    memory.blocked_objectives.clear();
    memory.published_topology.reset();
    static_assert(std::is_nothrow_move_assignable_v<WorkProgress>);
    world.get<WorkProgress>(entity) = WorkProgress{};
    static_assert(std::is_nothrow_move_assignable_v<WorkExecution>);
    auto& execution = world.get<WorkExecution>(entity);
    auto log = std::move(execution.log);
    execution = WorkExecution{};
    execution.log = std::move(log);
}

void AgentSimulation::Missions::erase(std::uint32_t actor) {
    const auto found = actors.find(actor);
    if (found == actors.end()) return;
    auto& world = simulation.world_entities();
    const auto entity = found->second;
    world.remove<WorkAssignment>(entity);
    world.remove<AgentMemory>(entity);
    world.remove<WorkProgress>(entity);
    world.remove<WorkExecution>(entity);
    actors.erase(found);
}

AgentSimulation::AgentSimulation(Simulation& world, CivilianSchedule settings)
    : simulation(world), bound_session(world.session_generation()), runtime({}, WorldAgentStore{world}),
      schedule(settings), missions(world) {
    if (simulation.agent_controller) throw std::logic_error("world already has an agent controller");
    simulation.agent_controller = this;
}

void AgentSimulation::clear_snapshot(Simulation& world) {
    if (!world.agent_controller) return;
    world.civilian_acceleration.clear();
    auto& entities = world.world_entities();
    entities.remove_all<AgentMemory>();
    entities.remove_all<WorkProgress>();
    entities.remove_all<WorkExecution>();
    entities.remove_all<StationServices>();
    for (auto [entity, identity, assignment] : entities.view<Identity, WorkAssignment>()) {
        world.pin_coast_detail(identity.id, false);
        if (auto* hold = entities.try_get<CargoManifest>(entity)) {
            world.assign_cargo_amount(identity.id, 0);
            hold->cargo_order.reset();
            hold->cargo_task.reset();
        }
    }
    entities.remove_all<WorkAssignment>();
    WorldAgentStore::clear_snapshot(world);
    world.agent_controller = nullptr;
}

void AgentSimulation::remove_controller(std::uint32_t id) {
    if (!missions.contains(id)) return;
    runtime.agents().erase(id);
    missions.erase(id);
    wake_index.erase(id);
    collision_alerts.erase(id);
    last_logged.erase(id);
}

bool AgentSimulation::references_model(std::uint32_t id) const {
    if (service_beacons.contains(id) || logistics.busy(id)) return true;
    if (const auto permit = strategy_permit(id); permit && permit->owner != agents::Controller::Agent) return true;
    if (std::ranges::any_of(strategy_queue, [&](const auto& intent) {
            const auto* order = delivery_order(intent.id);
            return order && order->ship == id;
        })) return true;
    if (const auto mission = missions.find(id); mission &&
        (mission->assignment.task.role != agents::Role::Idle || mission->execution.pending ||
         mission->execution.service_ticket || player_commands.contains(id))) return true;
    for (const auto& [key, depot] : depots()) {
        if (depot.station == id) return true;
    }
    for (const auto& [actor, entity] : missions.index()) {
        const auto work = missions.at(actor);
        if ((work.assignment.task.service && work.assignment.task.service->client == id) || work.execution.reserved_station == id) return true;
    }
    return false;
}

AgentSimulation::~AgentSimulation() {
    if (!current_session()) return;
    simulation.civilian_acceleration.clear();
    while (!missions.index().empty()) {
        const auto actor = missions.index().begin()->first;
        const auto mission = missions.at(actor);
        if (mission.execution.service_ticket) {
            if (auto* service = find_service(mission.execution.reserved_station)) service->cancel(mission.execution.service_ticket);
        }
        clear_cargo(actor);
        runtime.agents().erase(actor);
        missions.erase(actor);
        simulation.pin_coast_detail(actor, false);
    }
    for (const auto& [station, point] : service_beacons) {
        simulation.world_entities().remove<StationServices>(simulation.world_entities().resolve(station));
    }
    simulation.agent_controller = nullptr;
}

agents::StationService* AgentSimulation::find_service(std::uint32_t station) const noexcept {
    auto& world = simulation.world_entities();
    auto* services = world.try_get<StationServices>(world.resolve(station));
    return services ? services->service.get() : nullptr;
}

agents::StationService& AgentSimulation::station_service(std::uint32_t station) const {
    auto* service = find_service(station);
    if (!service) throw std::logic_error("station has no configured service");
    return *service;
}

} // namespace sim
