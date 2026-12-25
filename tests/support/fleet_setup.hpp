#pragma once

#include "sim/world/frontier.hpp"

#include <algorithm>
#include <stdexcept>

namespace fleet_setup {

inline void survey(sim::Frontier& scene) {
    const auto& settlements = scene.outposts();
    for (std::size_t i = 0; i < settlements.size(); ++i) {
        const auto& base = settlements[i];
        const auto& graph = scene.world().route_graph();
        const auto* node = graph.find_node_by_beacon(base.beacon);
        const auto outgoing = graph.outgoing_edges(node->id);
        std::size_t next = 0;
        for (auto ship : base.ships) {
            std::uint32_t target = base.beacon;
            if (!outgoing.empty()) {
                const auto* edge = graph.find_edge(outgoing[next++ % outgoing.size()]);
                target = graph.find_node(edge->to_node_id)->beacon_id;
            }
            sim::CivilianTask task{};
            task.id = ship;
            task.role = agents::Role::Scout;
            task.local_charts = true;
            task.objectives = {target};
            if (!scene.civilians().assign(ship, std::move(task), base.beacon))
                throw std::logic_error("failed to assign survey");
        }
    }
}

inline std::uint64_t delivery(sim::Frontier& scene, std::uint32_t demand, bool depart = false) {
    const auto& ports = scene.outposts();
    if (ports.size() < 2 || ports.front().ships.empty()) throw std::invalid_argument("delivery requires two ports and a ship");
    const auto ship = ports.front().ships.front();
    const auto* actor = scene.world().find_spacecraft(ship);
    const auto amount = std::min<std::uint64_t>(actor->cargo_capacity_lots, demand);
    for (auto id : scene.survey(ship)) {
        if (scene.observation(ship, id)->remaining < amount || !scene.extract(ship, id, amount)) continue;
        const auto order = scene.request_supply(ship, ports[1].depot);
        if (!order) throw std::runtime_error("initial delivery refused");
        const auto deadline = scene.world().tick() + 60 * travel::ticks_per_second;
        while (depart && actor->physically_present()) {
            const auto* state = scene.civilians().delivery_order(order);
            if (!state || state->status == sim::DeliveryStatus::Denied || scene.world().tick() >= deadline)
                throw std::runtime_error("delivery failed to enter transit");
            scene.step();
        }
        return order;
    }
    throw std::invalid_argument("insufficient starting resources");
}

} // namespace fleet_setup
