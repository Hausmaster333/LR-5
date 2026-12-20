#include <sim/agent_simulation.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace sim {

bool AgentSimulation::add_depot(std::uint32_t beacon, std::uint64_t stock, std::uint64_t capacity,
                               std::uint64_t desired, std::uint32_t station, CargoKind kind) {
    const auto* system = simulation.find_star_system_for_beacon(beacon);
    if (!system) return false;
    if (station) {
        const auto* facility = simulation.find_station(station);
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

bool AgentSimulation::at_depot(const Spacecraft& ship, std::uint32_t beacon) const {
    const auto* anchor = simulation.find_beacon(beacon);
    const auto* system = simulation.find_star_system_for_beacon(beacon);
    return anchor && system && ship.current_system_id == system->id && !ship.warp_drive.active() &&
        (ship.body.position - anchor->body.position).length() <= anchor->activation_radius;
}

bool AgentSimulation::can_dispatch(std::uint32_t id) const {
    const auto* ship = simulation.find_spacecraft(id);
    if (!strategy_permission || !ship || !ship->alive() || !ship->cargo_capacity_lots || ship->engines.empty() || logistics.busy(id) ||
        ship->warp_drive.active() || simulation.ship_faction(id) != strategy_permission) return false;
    const auto* agent = runtime.agents().find(id);
    if (!agent) return id != simulation.active_spacecraft_id_value();
    const auto& mission = missions.at(id);
    return agent->role == agents::Role::Cargo && agent->control.permit().owner == agents::Controller::Agent &&
        complete(id) && !mission.pending && !mission.service_ticket;
}

std::uint64_t AgentSimulation::submit_delivery(std::uint32_t ship, std::uint32_t source,
                                              std::uint32_t destination, std::uint64_t amount) {
    const auto id = logistics.submit(ship, source, destination, amount, strategy_permission);
    try {
        strategy_queue.push_back(id);
    } catch (...) {
        logistics.deny(id, "Не удалось поставить приказ в очередь");
        throw;
    }
    return id;
}

void AgentSimulation::assign_delivery_task(const DeliveryOrder& order, std::uint32_t start, Route witness) {
    CivilianTask task{};
    task.id = 0x80000000U + static_cast<std::uint32_t>(order.id);
    task.role = agents::Role::Cargo;
    task.pickup = order.source;
    task.objectives = {order.destination};
    if (auto* agent = runtime.agents().find(order.ship)) {
        Mission replacement{};
        replacement.task = std::move(task);
        replacement.current_beacon = start;
        replacement.delivery = order.id;
        replacement.strategy_route = std::move(witness);
        missions.at(order.ship) = std::move(replacement);
        agent->plan = {};
        agent->goal.reset();
        agent->retry = {};
        agent->last_plan_status.reset();
        awaken(order.ship);
    } else {
        if (!assign(order.ship, std::move(task), start)) throw std::logic_error("strategy agent setup failed");
        auto& mission = missions.at(order.ship);
        mission.delivery = order.id;
        mission.strategy_route = std::move(witness);
    }
}

void AgentSimulation::apply_strategy_commands() {
    // Один приказ на границе тика (до двух плеч); очередь сохраняет порядок выдачи.
    if (strategy_queue.empty()) return;
    const auto id = strategy_queue.front();
    strategy_queue.pop_front();
    const auto& order = *logistics.get(id);
    if (!strategy_permission || order.authority != strategy_permission || !can_dispatch(order.ship)) {
        logistics.deny(id, "Нет полномочий или корабль занят");
        return;
    }
    if (!depot_available(order.ship, order.source) || !depot_available(order.ship, order.destination) ||
        order.source == order.destination || !order.amount) {
        logistics.deny(id, "Склад или количество недоступны");
        return;
    }
    const auto* ship = simulation.find_spacecraft(order.ship);
    if (order.amount > ship->cargo_capacity_lots) {
        logistics.deny(id, "Груз превышает ёмкость корабля");
        return;
    }
    const auto* system = simulation.find_star_system(ship->current_system_id);
    if (!system || system->navigation_beacons.empty()) {
        logistics.deny(id, "В системе корабля нет маяка");
        return;
    }
    std::uint32_t start{};
    auto nearest = std::numeric_limits<double>::infinity();
    for (const auto& beacon : system->navigation_beacons) {
        const auto distance = (ship->body.position - beacon.body.position).length();
        if (distance < nearest || (distance == nearest && beacon.id < start)) {
            nearest = distance;
            start = beacon.id;
        }
    }
    if (ship->docking) {
        const auto service = service_points.find(ship->docking->station_id);
        if (service != service_points.end()) start = service->second.beacon;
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
        const auto deadhead = simulation.preview_hierarchical_for_ship(order.ship, start, order.source,
                                                                      strategic_navigation);
        if (!deadhead.success) {
            logistics.deny(id, "Нет доступа к погрузке");
            return;
        }
        for (const auto& leg : deadhead.routes.front().legs) {
            const travel::Resources debit{std::ceil(leg.quote.metrics.use.fuel_kg),
                                         std::ceil(leg.quote.metrics.use.energy_j)};
            if (!travel::can_pay(remaining,debit)) {
                logistics.deny(id, "Не хватает ресурса на подлёт к погрузке");
                return;
            }
            remaining.fuel_kg -= debit.fuel_kg;
            remaining.energy_j -= debit.energy_j;
        }
    }
    const auto route = simulation.preview_hierarchical_for_ship(order.ship, order.source,
        order.destination, strategic_navigation, nullptr, remaining);
    if (!route.success) {
        logistics.deny(id, route.error);
        return;
    }
    if (!logistics.reserve(id)) {
        logistics.deny(id, "Недостаточно товара или свободной ёмкости");
        return;
    }
    try {
        assign_delivery_task(order, start, route.routes.front());
    } catch (...) {
        logistics.abort(id);
        throw;
    }
}

}
