#include "work_rules.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace sim {

double AgentSimulation::terminal_range(std::uint32_t ship, std::uint32_t station) const {
    const auto& world = std::as_const(simulation).world_entities();
    const auto* sender = world.try_get<CargoTerminal>(world.resolve(ship));
    const auto* receiver = world.try_get<CargoTerminal>(world.resolve(station));
    return sender && receiver ? std::min(sender->range_m, receiver->range_m) : 0.;
}

agents::ApproachStatus AgentSimulation::approach_to_depot(const FlightRead& ship, Mission& mission,
                                                         const Depot& depot) {
    using agents::ApproachStatus;
    // Только абстрактные узлы без физического владельца обслуживаются у маяка.
    if (!depot.station) return at_anchor(ship, depot.beacon) ? ApproachStatus::Arrived : ApproachStatus::Rejected;
    return approach_to_station(ship, mission, depot.station, terminal_range(ship.id, depot.station),
                               civilian_rules::minimum_fuel(ship));
}

agents::ApproachStatus AgentSimulation::approach_to_station(const FlightRead& ship, Mission& mission,
        std::uint32_t station, double range, double reserve) {
    using agents::ApproachStatus;
    const auto* host = simulation.find_docking_host(station);
    if (!host || !host->operational() || ship.warp_drive.active() ||
        !ship.physically_present_in(host->current_system_id)) return ApproachStatus::Rejected;
    if (ship.docking)
        return ship.docking->station_id == station ? ApproachStatus::Arrived : ApproachStatus::Rejected;

    const auto offset = ship.body.position - host->structural_origin();
    const auto velocity = ship.body.velocity - simulation.point_velocity(host->body, host->structural_origin());
    if (!ship.docking_assist && range > 0 && offset.length() <= range && velocity.length() <= 5.0)
        return ApproachStatus::Arrived;

    auto& execution = mission.execution;
    if (!execution.approach_started) execution.approach_started = now;
    constexpr auto timeout = 300 * travel::ticks_per_second;
    const auto elapsed = now - *execution.approach_started;
    if (elapsed >= timeout) return ApproachStatus::Rejected;
    if (ship.docking_assist) {
        execution.cargo_phase = CargoPhase::Docking;
        return ship.docking_assist->station_id == station ?
            ApproachStatus::Steering : ApproachStatus::Rejected;
    }
    execution.cargo_phase = CargoPhase::Approach;

    Vec2 target;
    if (range > 0) {
        // Подходим со своей стороны, не направляя всех перевозчиков в центр склада.
        target = host->structural_origin() + offset.normalized() * (range * 0.83);
    } else if (offset.length() > 2000.) {
        // До захода на причал нет смысла проверять каждую бронь на каждом тике.
        target = host->structural_origin() + offset.normalized() * 1100.;
    } else {
        const auto solution = simulation.docking_solution_for(ship, station);
        if (!solution.has_port) {
            if (!simulation.suitable_port_exists(ship.id, station)) return ApproachStatus::Rejected;
            execution.cargo_phase = CargoPhase::WaitingForPort;
            return simulation.queue_civilian_acceleration(ship.id, -velocity, reserve)
                ? ApproachStatus::Steering : ApproachStatus::Rejected;
        }
        if (solution.distance <= 320 && solution.relative_speed <= 25) {
            if (simulation.try_toggle_docking_for_ship(ship.id, station, true).success) {
                execution.cargo_phase = CargoPhase::Docking;
                return ApproachStatus::Steering;
            }
        }
        const auto& port = *std::ranges::find(host->ports, solution.port_id, &DockingPort::id);
        target = host->world_point(port.local_position) + host->world_direction(port.outward_normal) * 180.;
    }
    const auto delta = target - ship.body.position;
    // Манёвры между зоной выхода из варпа и доками проходят в общем потоке.
    // Ограничиваем скорость сближения даже при большом запасе тяги.
    // Для захода на заправку оставляем запас на торможение и мягкий захват.
    const auto speed = execution.service_ticket ? 24. : civilian_rules::harbor_speed;
    const auto decision = agents::civilian_approach({{delta.x, delta.y}, {velocity.x, velocity.y},
        ship.fuel_mass, elapsed, 0, true, true}, {40, 2e6, speed, 32, 4,
        reserve, timeout, timeout});
    if (decision.status == ApproachStatus::Rejected ||
        !simulation.queue_civilian_acceleration(ship.id, {decision.acceleration.x, decision.acceleration.y},
            reserve)) return ApproachStatus::Rejected;
    return ApproachStatus::Steering;
}

std::optional<agents::ActionOutcome> AgentSimulation::transfer_order(const FlightRead& ship, Mission& mission,
                                                                   const agents::PlannedAction& action) {
    using agents::ActionOutcome;
    if (!mission.assignment.delivery || !ship.alive()) return ActionOutcome::Rejected;
    const auto& order = *logistics.get(*mission.assignment.delivery);
    const bool loading = action.kind == agents::ActionKind::Load;
    const auto id = loading ? order.source : order.destination;
    const auto& depot = depots().at(id);
    if (order.ship != ship.id || depot.beacon != action.target || !depot_available(ship.id, id) ||
        order.status != (loading ? DeliveryStatus::Reserved : DeliveryStatus::InCargo))
        return ActionOutcome::Rejected;
    const auto status = approach_to_depot(ship, mission, depot);
    auto& execution = mission.execution;
    if (status != agents::ApproachStatus::Arrived) {
        execution.contact_ticks = 0;
        if (status == agents::ApproachStatus::Steering) return std::nullopt;
        return ActionOutcome::Rejected;
    }
    // Связь должна оставаться непрерывной. Пока она не подтверждена,
    // партия принадлежит прежнему владельцу, а отмена безопасна.
    if (loading && order.purpose == DeliveryPurpose::Extraction) {
        const auto* rig = mining_rig(simulation.world_entities(), ship.id);
        const auto* site = logistics.field(depot);
        if (!rig || !site || site->system != ship.current_system_id) return ActionOutcome::Rejected;
        const auto* system = simulation.find_star_system(site->system);
        const auto* parent = find_celestial_body(*system, site->parent);
        const auto point = parent->body.position + site->offset_at(parent->mass, simulation.time());
        if ((point - ship.body.position).length() > rig->reach_m) return ActionOutcome::Rejected;
        execution.cargo_phase = CargoPhase::Mining;
        const auto duration = order.amount * site->difficulty * travel::ticks_per_second / rig->lots_per_second;
        if (++execution.contact_ticks < duration) return std::nullopt;
    } else if (depot.station) {
        const auto phase = ship.docked() ? CargoPhase::Docked : CargoPhase::Remote;
        if (execution.cargo_phase != phase) execution.contact_ticks = 0;
        execution.cargo_phase = phase;
        const auto duration = ship.docked() ? 2 * travel::ticks_per_second : travel::ticks_per_second / 2;
        if (++execution.contact_ticks < duration) return std::nullopt;
    }

    auto& world = simulation.world_entities();
    const auto entity = world.resolve(ship.id);
    auto* hold = world.try_get<CargoManifest>(entity);
    if (!hold) return ActionOutcome::Rejected;
    const auto& cargo = world.get<AssemblyResources>(entity).totals;
    const bool docked = ship.docked() && depot.station;
    if (loading) {
        if (hold->cargo_order || cargo.cargo_lots || order.amount > cargo.cargo_capacity ||
            !simulation.assign_cargo_amount(ship.id, order.amount)) return ActionOutcome::Rejected;
        if (!logistics.load(order.id, ship.id, id, docked)) {
            simulation.assign_cargo_amount(ship.id, 0);
            return ActionOutcome::Rejected;
        }
        hold->cargo_order = order.id;
    } else {
        if (hold->cargo_order != order.id || cargo.cargo_lots != order.amount ||
            !logistics.deliver(order.id, ship.id, id, docked)) return ActionOutcome::Rejected;
        mission.progress.visited.push_back(action.target);
        finish_delivery_mission(ship.id, true);
    }
    if (docked) simulation.try_toggle_docking_for_ship(ship.id, depot.station);
    return ActionOutcome::Succeeded;
}

} // namespace sim
