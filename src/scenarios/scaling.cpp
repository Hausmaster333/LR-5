#include "scenarios/scaling.hpp"
#include "scenarios/lr5.hpp"

#include <algorithm>

namespace sim {

std::vector<std::uint32_t> populate_scale_world(Simulation& world, AgentSimulation& agents,
                                                       std::uint32_t count, std::uint32_t hot_every) {
    if (count < 2 || count > 2048) throw std::invalid_argument("scale fixture size");
    worldgen::World catalog;
    catalog.seed = world.seed();
    for (std::uint32_t i = 0; i < count; ++i) {
        const auto id = i + 1U;
        catalog.systems.push_back({{id, {double(i % 64), double(i / 64)}}, 1U,
                                   "Civilian sector " + std::to_string(id), false});
        if (i) catalog.connections.push_back({i, id, 1, true});
    }
    const GeneratedRegionEntry entry{scenarios::lr5_interstellar_entry, 1, 1, true, 1.0, 0.0, 0.0, {}};
    const auto regions = world.install_generated_region(catalog, {}, std::span{&entry, 1U});
    std::vector<std::uint32_t> ships;
    ships.reserve(count);
    const auto model = scenarios::civilian_design(world, scenarios::CivilianModelRole::Coaster);
    for (const auto& region : regions) {
        const auto* anchor = world.find_beacon(region.beacon_id);
        const auto phase = std::atan2(anchor->body.position.y, anchor->body.position.x);
        const auto add = [&](double offset) {
            const auto id = world.spawn_model(scenarios::circular_placement(world, model,
                region.system_id, anchor->orbit.semi_major_axis + offset, phase));
            CivilianTask task{};
            task.id = id;
            task.role = agents::Role::Scout;
            task.objectives = {region.beacon_id};
            if (!agents.assign(id, task, region.beacon_id)) throw std::logic_error("invalid survey fixture");
            ships.push_back(id);
        };
        add(0);
        if (hot_every && region.source_id % hot_every == 0) add(100'000);

    }
    return ships;
}

} // namespace sim
