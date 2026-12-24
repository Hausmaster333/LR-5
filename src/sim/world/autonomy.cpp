#include <sim/world/frontier.hpp>

#include <algorithm>
#include <utility>
#include <set>

namespace sim {

void Frontier::collect_orders() {
    // Квитанции стратегии и диспетчера принадлежат одному журналу с последовательными ID.
    while (agents.delivery_order(last_order + 1)) {
        pending_orders.push_back(last_order + 1);
        ++last_order;
    }
    activity.in_cargo = 0;
    std::erase_if(pending_orders, [&](auto id) {
        const auto& order = *agents.delivery_order(id);
        switch (order.status) {
            case DeliveryStatus::Queued:
            case DeliveryStatus::Reserved:
                return false;
            case DeliveryStatus::InCargo:
                activity.in_cargo += order.amount;
                return false;
            case DeliveryStatus::Delivered:
                ++activity.delivered;
                break;
            default:
                ++activity.rejected;
                break;
        }
        return true;
    });
    activity.active_orders = pending_orders.size();
}

void Frontier::explore() {
    const auto& graph = simulation.route_graph();
    for (auto id : scouts) {
        const auto* ship = simulation.find_spacecraft(id);
        if (!ship || !ship->alive() || !ship->physically_present() || ship->warp_drive.active() ||
            (agents.inspect(id) && !agents.complete(id)) || id == simulation.active_spacecraft_id_value()) continue;
        const auto port = std::ranges::find(settlements, ship->current_system_id, &Outpost::system);
        if (port == settlements.end()) continue;
        const auto* node = graph.find_node_by_beacon(port->beacon);
        if (!node) continue;
        const auto edges = graph.outgoing_edges(node->id);
        if (edges.empty() || task_sequence == 0x7fffffffU) continue;
        const auto offset = (simulation.tick() / travel::ticks_per_second + id) % edges.size();
        auto target = port->beacon;
        for (std::size_t i = 0; i < edges.size(); ++i) {
            const auto* edge = graph.find_edge(edges[(offset + i) % edges.size()]);
            target = graph.find_node(edge->to_node_id)->beacon_id;
            const auto* system = simulation.find_star_system_for_beacon(target);
            if (!system) continue;
            const auto& known = observations[id];
            if (std::ranges::none_of(known, [&](const auto& entry) {
                return entry.second.system == system->id;
            })) break;
        }
        CivilianTask task{};
        task.id = ++task_sequence;
        task.role = agents::Role::Scout;
        task.local_charts = true;
        task.objectives = {target};
        agents.assign(id, std::move(task), port->beacon);
    }
}

void Frontier::organize() {
    const auto now = simulation.tick();
    if (now && now % consumption_period == 0) {
        for (const auto& [beacon, depot] : agents.depots()) {
            const auto amount = std::min(depot.desired, depot.stock - depot.reserved_out);
            if (agents.logistics.consume(beacon, amount)) activity.consumed += amount;
        }
    }
    if (now % travel::ticks_per_second) return;
    explore();
    // FIFO резервирует на тике. Здесь учитываем ещё не разобранные предложения.
    std::map<std::uint32_t, std::uint64_t> incoming, outgoing;
    std::set<std::uint32_t> queued;
    for (const auto& intent : agents.strategy_queue) {
        const auto& order = *agents.delivery_order(intent.id);
        if (order.status != DeliveryStatus::Queued || !order.amount ||
            !agents.depots().contains(order.source) || !agents.depots().contains(order.destination) ||
            order.source == order.destination || !agents.can_dispatch(order.ship)) continue;
        const auto& source = agents.depots().at(order.source);
        if (order.amount > source.stock - source.reserved_out - outgoing[order.source] ||
            !queued.insert(order.ship).second) continue;
        outgoing[order.source] += order.amount;
        auto& pending = incoming[order.destination];
        pending += std::min(order.amount, agents.depots().at(order.destination).shortage() - pending);
    }

    // Свободные перевозчики сначала обслуживают собственный порт.
    std::set<std::uint32_t> returning;
    std::map<std::uint32_t, std::vector<std::uint32_t>> free_ships;
    for (std::size_t i = 0; i < carriers.size(); ++i) {
        const auto id = carriers[(i + now / travel::ticks_per_second) % carriers.size()];
        if (queued.contains(id)) continue;
        if (!agents.can_dispatch(id)) {
            const auto mission = agents.missions.find(id);
            if (mission && mission->assignment.task.reposition && !agents.complete(id)) {
                const auto* actor = simulation.find_spacecraft(id);
                if (actor && actor->alive()) returning.insert(mission->assignment.task.pickup);
            }
            continue;
        }
        const auto* ship = simulation.find_spacecraft(id);
        if (agents.critical_for_service(*ship) || !ship->physically_present()) continue;
        free_ships[ship->current_system_id].push_back(id);
    }
    std::map<std::uint32_t, std::uint64_t> demand;
    for (const auto& [beacon, depot] : agents.depots()) {
        if (depot.shortage() > incoming[beacon]) demand.emplace(beacon, depot.shortage() - incoming[beacon]);
    }
    // Добытчики остаются резервом перевозки. Сначала используем свободные борта всей сети.
    std::map<std::uint32_t, std::uint32_t> miners;
    for (const auto& port : settlements) {
        const auto& depot = agents.depots().at(port.beacon);
        auto& local = free_ships[port.system];
        // Местная добыча пополняет экспортный склад только при наличии места.
        if (port.exporter && !local.empty()) {
            const auto miner = local.back();
            if (local_deposits.contains(port.system) && std::ranges::any_of(local_deposits.at(port.system),
                    [&](auto site) { return deposits[site].remaining > 0; })) {
                miners.emplace(port.system, miner);
                local.pop_back();
            }
            const auto room = depot.capacity - depot.stock - depot.reserved_in;
            if (room) {
                for (auto site : survey(miner)) {
                    const auto amount = std::min({room, deposits[site].remaining,
                        simulation.find_spacecraft(miner)->cargo_capacity_lots});
                    if (extract(miner, site, amount)) break;
                }
            }
        }
    }
    const auto second = now / travel::ticks_per_second;
    for (std::size_t offset = 0; offset < settlements.size(); ++offset) {
        const auto& port = settlements[(second + offset) % settlements.size()];
        const auto& depot = agents.depots().at(port.beacon);
        auto& local = free_ships[port.system];
        const auto available = depot.stock - depot.reserved_out - outgoing[port.beacon];
        if (available <= depot.desired || demand.empty()) continue;
        auto surplus = available - depot.desired;
        // Предложение ещё не резерв. Не обещаем одну партию дважды в одном проходе.
        while (surplus && !demand.empty()) {
            auto* pool = &local;
            if (pool->empty()) {
                const auto origin = simulation.find_star_system(port.system)->interstellar_position_ly;
                double best = 0;
                for (auto& [system, candidates] : free_ships) {
                    if (candidates.empty()) continue;
                    const auto delta = simulation.find_star_system(system)->interstellar_position_ly - origin;
                    if (pool->empty() || delta.length_squared() < best) {
                        best = delta.length_squared();
                        pool = &candidates;
                    }
                }
                if (pool->empty()) {
                    const auto miner = miners.find(port.system);
                    if (miner == miners.end()) break;
                    local.push_back(miner->second);
                    miners.erase(miner);
                }
            }
            const auto id = pool->back();
            pool->pop_back();
            auto request = demand.lower_bound(settlements[second % settlements.size()].beacon);
            if (request == demand.end()) request = demand.begin();
            const auto amount = std::min({surplus, request->second, simulation.find_spacecraft(id)->cargo_capacity_lots});
            agents.submit_delivery(id, port.beacon, request->first, amount,
                DeliveryPurpose::Supply);
            surplus -= amount;
            request->second -= amount;
            if (!request->second) demand.erase(request);
        }
    }

    // Возвращаем свободную смену к пустому складу реальным рейсом без груза.
    for (const auto& port : settlements) {
        if (!port.exporter || miners.contains(port.system) || returning.contains(port.beacon) ||
            agents.depots().at(port.beacon).stock ||
            !free_ships[port.system].empty() || !local_deposits.contains(port.system)) continue;
        if (std::ranges::none_of(local_deposits.at(port.system),
                [&](auto site) { return deposits[site].remaining > 0; })) continue;
        for (const auto& from : settlements) {
            auto& pool = free_ships[from.system];
            if (from.exporter || pool.empty() || task_sequence == 0x7fffffffU) continue;
            CivilianTask task{};
            task.id = ++task_sequence;
            task.role = agents::Role::Cargo;
            task.reposition = true;
            task.pickup = port.beacon;
            task.objectives = {port.beacon};
            if (agents.assign(pool.back(), std::move(task), from.beacon)) {
                pool.pop_back();
                break;
            }
        }
    }
}

} // namespace sim
