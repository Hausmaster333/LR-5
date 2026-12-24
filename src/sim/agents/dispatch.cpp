#include <sim/agents/agent_simulation.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace sim {

bool AgentSimulation::add_depot(std::uint32_t beacon, std::uint64_t stock, std::uint64_t capacity,
                               std::uint64_t desired, std::uint32_t station, CargoKind kind) {
    if (!current_session()) return false;
    const auto* system = simulation.find_star_system_for_beacon(beacon);
    if (!system) return false;
    if (station) {
        const auto* facility = simulation.find_docking_host(station);
        if (!facility || facility->current_system_id != system->id) return false;
    }
    const auto [it, inserted] = depot_stations.emplace(beacon, station);
    if (!inserted) return false;
    try {
        if (logistics.add(beacon, stock, capacity, desired, kind)) return true;
    } catch (...) {
        depot_stations.erase(it);
        throw;
    }
    depot_stations.erase(it);
    return false;
}

bool AgentSimulation::depot_available(std::uint32_t ship, std::uint32_t beacon) const {
    const auto found = depot_stations.find(beacon);
    return found != depot_stations.end() &&
        (!found->second || simulation.station_access_for_ship(ship, found->second));
}

bool AgentSimulation::at_depot(const FlightRead& ship, std::uint32_t beacon) const {
    return !ship.warp_drive.active() && in_beacon_zone(ship, beacon);
}

void AgentSimulation::configure_strategy(factions::FactionId faction) {
    require_current_session();
    if (strategy_permission == faction) return;
    if (strategy_epoch == std::numeric_limits<std::uint64_t>::max())
        throw std::overflow_error("strategy control epoch exhausted");
    strategy_permission = faction;
    ++strategy_epoch;
}

std::optional<agents::ControlPermit> AgentSimulation::strategy_permit(std::uint32_t ship) const noexcept {
    if (const auto agent = runtime.agents().find(ship)) return agent->control.permit();
    return std::nullopt;
}

bool AgentSimulation::can_view_dispatch(std::uint32_t id) const {
    if (!current_session()) return false;
    const auto* ship = simulation.find_spacecraft(id);
    return strategy_permission && ship && ship->cargo_capacity_lots &&
        !ship->engines.empty() && id != simulation.active_spacecraft_id_value() &&
        simulation.ship_faction(id) == strategy_permission;
}

bool AgentSimulation::can_dispatch(std::uint32_t id) const {
    const auto* ship = simulation.find_spacecraft(id);
    if (!can_view_dispatch(id) || !ship->alive() || logistics.busy(id) ||
        ship->docking_assist || ship->warp_drive.active()) return false;
    const auto agent = runtime.agents().find(id);
    if (!agent) return true;
    const auto mission = missions.at(id);
    return agent->role == agents::Role::Cargo && agent->control.permit().owner == agents::Controller::Agent &&
        (mission.progress.work_retired || complete(id)) && !mission.execution.pending && !mission.execution.service_ticket;
}

bool AgentSimulation::delivery_loaded(std::uint32_t ship, const Mission& mission) const {
    const auto& world = std::as_const(simulation).world_entities();
    const auto entity = world.resolve(ship);
    const auto* hold = world.try_get<CargoManifest>(entity);
    if (!hold || !world.get<AssemblyResources>(entity).totals.cargo_lots) return false;
    return mission.assignment.delivery ? hold->cargo_order == mission.assignment.delivery : hold->cargo_task == mission.assignment.task.id;
}

void AgentSimulation::clear_cargo(std::uint32_t ship) {
    auto& world = simulation.world_entities();
    const auto entity = world.resolve(ship);
    if (auto* hold = world.try_get<CargoManifest>(entity)) {
        simulation.assign_cargo_amount(ship, 0);
        hold->cargo_order.reset();
        hold->cargo_task.reset();
    }
}

void AgentSimulation::finish_delivery_mission(std::uint32_t ship, bool confirm_current_effect) {
    auto mission = missions.at(ship);
    if (!mission.assignment.delivery) return;
    auto agent = runtime.agents().find(ship);
    if (!agent) return;
    auto* object = simulation.find_spacecraft(ship);
    mission.progress.work_retired = true;
    mission.assignment.delivery.reset();
    mission.assignment.strategy_route.reset();
    mission.assignment.logistics_access.reset();
    clear_cargo(ship);
    ++mission.progress.revision;
    agent->goal.reset();
    agent->retry.needs_plan = true;
    if (mission.execution.pending && mission.execution.pending->action.kind == agents::ActionKind::Travel) {
        mission.execution.retired_travel = mission.execution.pending->token;
        const auto phase = object ? object->warp_drive.execution.state : WarpState::Idle;
        if (phase == WarpState::Preparing || phase == WarpState::Opening) {
            // До допуска заявка принадлежит прежнему заказу. Принятый транзит не трогаем.
            simulation.cancel_warp_route_for_ship(ship);
        }
        if (mission.execution.approach_started || (object && object->warp_drive.active())) {
            agent->plan.request_replan();
            return;
        }
        report(ship, mission, agents::ActionOutcome::Cancelled);
    }
    if (mission.execution.pending) {
        // Уже принятый независимый сервис подтверждается обычным путём.
        agent->plan.request_replan();
    } else if (!confirm_current_effect) {
        agent->plan.reset();
    }
}

std::uint64_t AgentSimulation::submit_delivery(std::uint32_t ship, std::uint32_t source,
                                              std::uint32_t destination, std::uint64_t amount,
                                              DeliveryPurpose purpose) {
    require_current_session();
    strategy_queue.push_back({0, strategy_permit(ship), strategy_epoch});
    try {
        const auto id = logistics.submit(ship, source, destination, amount, strategy_permission, purpose);
        strategy_queue.back().id = id;
        return id;
    } catch (...) {
        strategy_queue.pop_back();
        throw;
    }
}

const CancellationReceipt* AgentSimulation::cancellation_receipt(std::uint64_t id) const noexcept {
    const auto found = cancellation_receipts.find(id);
    return found == cancellation_receipts.end() ? nullptr : &found->second;
}

bool AgentSimulation::can_cancel_delivery(std::uint64_t id) const {
    const auto* order = logistics.get(id);
    if (!order || !can_view_dispatch(order->ship) || order->authority != strategy_permission ||
        (order->status != DeliveryStatus::Queued && order->status != DeliveryStatus::Reserved)) return false;
    const auto permit = strategy_permit(order->ship);
    return !permit || permit->owner == agents::Controller::Agent;
}

std::uint64_t AgentSimulation::cancel_delivery(std::uint64_t order) {
    require_current_session();
    if (next_cancellation == std::numeric_limits<std::uint64_t>::max())
        throw std::overflow_error("strategy cancellation identity exhausted");
    const auto id = next_cancellation + 1;
    const auto* saved = logistics.get(order);
    cancellation_receipts.emplace(id, CancellationReceipt{order, CancellationStatus::Queued, {}});
    try {
        cancellation_queue.push_back({id, strategy_permission,
            saved ? strategy_permit(saved->ship) : std::nullopt, strategy_epoch});
    } catch (...) {
        cancellation_receipts.erase(id);
        throw;
    }
    return next_cancellation = id;
}

void AgentSimulation::apply_cancellation_commands() {
    while (!cancellation_queue.empty()) {
        const auto intent = cancellation_queue.front();
        auto& receipt = cancellation_receipts.at(intent.id);
        const auto* order = logistics.get(receipt.order);
        if (!order || !intent.authority || intent.authority != strategy_permission ||
            intent.epoch != strategy_epoch ||
            order->authority != intent.authority || simulation.ship_faction(order->ship) != intent.authority ||
            order->ship == simulation.active_spacecraft_id_value() ||
            intent.permit != strategy_permit(order->ship) ||
            (intent.permit && intent.permit->owner != agents::Controller::Agent)) {
            receipt.reason = "Нет полномочий отменить этот приказ";
            receipt.status = CancellationStatus::Denied;
        } else if (order->status == DeliveryStatus::Queued || order->status == DeliveryStatus::Reserved) {
            const bool had_mission = order->status == DeliveryStatus::Reserved;
            logistics.abort(order->id);
            receipt.status = CancellationStatus::Applied;
            cancellation_queue.pop_front();
            if (had_mission) finish_delivery_mission(order->ship);
            continue;
        } else {
            receipt.reason = order->status == DeliveryStatus::InCargo ?
                "Груз на борту: обычная отмена недоступна" : "Приказ уже завершён";
            receipt.status = CancellationStatus::Denied;
        }
        cancellation_queue.pop_front();
    }
}

void AgentSimulation::assign_delivery_task(const DeliveryOrder& order, std::uint32_t start, Route witness) {
    CivilianTask task{};
    task.id = 0x80000000U + static_cast<std::uint32_t>(order.id);
    task.role = agents::Role::Cargo;
    task.pickup = order.source;
    task.objectives = {order.destination};
    if (auto agent = runtime.agents().find(order.ship)) {
        WorkAssignment replacement{};
        replacement.task = std::move(task);
        replacement.route_anchor = start;
        replacement.delivery = order.id;
        replacement.strategy_route = std::move(witness);
        check_dispatch_fault(DispatchStage::Wake);
        awaken(order.ship);
        missions.replace(order.ship, std::move(replacement));
        agent->plan.reset();
        agent->goal.reset();
        agent->retry = {};
        agent->last_plan_status.reset();
    } else {
        try {
            if (!assign(order.ship, std::move(task), start))
                throw std::logic_error("strategy agent setup failed");
        } catch (...) {
            // Новый агент ещё не участвует ни в одном обходе этого тика.
            runtime.agents().erase(order.ship);
            missions.erase(order.ship);
            wake_index.erase(order.ship);
            throw;
        }
        auto mission = missions.at(order.ship);
        mission.assignment.delivery = order.id;
        mission.assignment.strategy_route = std::move(witness);
    }
}

void AgentSimulation::reconcile_delivery_commitments() {
    const auto& commitments = logistics.commitments();
    for (auto current = commitments.begin(); current != commitments.end();) {
        const auto [ship, id] = *current++;
        const auto* body = simulation.find_spacecraft(ship);
        const auto& order = *logistics.get(id);
        const bool destroyed = !body || !body->alive();
        const bool access_lost = order.status == DeliveryStatus::Reserved &&
            (!depot_available(ship, order.source) || !depot_available(ship, order.destination));
        if ((destroyed || access_lost) && logistics.abort(id, destroyed))
            finish_delivery_mission(ship);
    }
}

void AgentSimulation::apply_strategy_commands() {
    // Один приказ на границе тика (до двух плеч); очередь сохраняет порядок выдачи.
    reconcile_delivery_commitments();
    apply_cancellation_commands();
    while (!strategy_queue.empty() &&
           logistics.get(strategy_queue.front().id)->status != DeliveryStatus::Queued)
        strategy_queue.pop_front();
    if (strategy_queue.empty()) return;
    const auto intent = strategy_queue.front();
    const auto remove_resolved = [&] {
        if (logistics.get(intent.id)->status != DeliveryStatus::Queued)
            strategy_queue.pop_front();
    };
    // Пока проверка и расчёт плеч могут бросить, команда остаётся в FIFO.
    try {
        process_strategy_intent(intent);
    } catch (...) {
        remove_resolved();
        throw;
    }
    remove_resolved();
}

void AgentSimulation::process_strategy_intent(const StrategyIntent& intent) {
    const auto id = intent.id;
    const auto& order = *logistics.get(id);
    if (!strategy_permission || order.authority != strategy_permission || intent.epoch != strategy_epoch || intent.permit != strategy_permit(order.ship) ||
        !can_dispatch(order.ship)) {
        logistics.deny(id, "Нет полномочий или корабль занят");
        return;
    }
    if (!depot_available(order.ship, order.source) || !depot_available(order.ship, order.destination) ||
        order.source == order.destination || !order.amount) {
        logistics.deny(id, "Склад или количество недоступны");
        return;
    }
    const auto* ship = simulation.find_spacecraft(order.ship);
    if (critical_for_service(*ship)) {
        logistics.deny(id, "Сначала нужен сервис; груз не забронирован");
        return;
    }
    if (order.amount > ship->cargo_capacity_lots) {
        logistics.deny(id, "Груз превышает ёмкость корабля");
        return;
    }
    const auto* system = simulation.find_star_system(ship->current_system_id);
    if (!system || system->navigation_beacons.empty()) {
        logistics.deny(id, "В системе корабля нет маяка");
        return;
    }
    std::uint32_t start = at_depot(*ship, order.source) ? order.source : 0;
    const bool already_at_source = start != 0;
    auto nearest = std::numeric_limits<double>::infinity();
    for (const auto& beacon : system->navigation_beacons) {
        if (already_at_source || !at_depot(*ship, beacon.id)) continue;
        const auto distance = (ship->body.position - beacon.body.position).length();
        if (distance < nearest || (distance == nearest && beacon.id < start)) {
            nearest = distance;
            start = beacon.id;
        }
    }
    if (!already_at_source && ship->docking) {
        const auto service = service_beacons.find(ship->docking->station_id);
        if (service != service_beacons.end()) start = service->second;
        else {
            logistics.deny(id, "У текущего дока нет навигационного причала");
            return;
        }
    }
    if (!start || !at_depot(*ship, start)) {
        logistics.deny(id, "Корабль вне рабочей зоны ближайшего маяка");
        return;
    }
    travel::Resources remaining{ship->fuel_mass, ship->warp_energy_j};
    if (start != order.source) {
        check_dispatch_fault(DispatchStage::Deadhead);
        const auto deadhead = simulation.preview_hierarchical_for_ship(order.ship, start, order.source,
                                                                      strategic_navigation);
        if (!deadhead.success) {
            logistics.deny(id, "Нет доступа к погрузке");
            return;
        }
        for (const auto& leg : deadhead.routes.front().legs) {
            if (!travel::debit(remaining, travel::conservative_debit(leg.quote.metrics.use))) {
                logistics.deny(id, "Не хватает ресурса на подлёт к погрузке");
                return;
            }
        }
    }
    check_dispatch_fault(DispatchStage::Delivery);
    const auto route = simulation.preview_hierarchical_for_ship(order.ship, order.source,
        order.destination, strategic_navigation, nullptr, remaining);
    if (!route.success) {
        logistics.deny(id, route.error);
        return;
    }
    std::string assignment_failed = "Не удалось назначить работу; груз не забронирован";
    try {
        if (!logistics.reserve_and_assign(id, [&] {
            check_dispatch_fault(DispatchStage::Assignment);
            assign_delivery_task(order, start, route.routes.front());
        })) {
            logistics.deny(id, "Изменились запасы, потребность или доступная ёмкость");
        }
    } catch (...) {
        logistics.deny(id, std::move(assignment_failed));
        throw;
    }
}

}
