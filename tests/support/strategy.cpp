#include "support/strategy.hpp"
#include "support/test_world.hpp"

#include <algorithm>

namespace sim {

StrategyScenario create_strategy_scenario(Simulation& world, AgentSimulation& agents) {
    worldgen::World catalog;
    catalog.seed = world.seed();
    catalog.systems = {{{1,{0,0}}, 1, "Nexus Depot", false},
                       {{2,{1,2}}, 1, "Nexus Transfer", false},
                       {{3,{2,0}}, 1, "Nexus Receiving", false}};
    catalog.connections = {{1,3,4,false}, {1,2,5,true}, {2,3,5,true}};
    for (std::uint32_t id = 4; id <= 10; ++id) {
        catalog.systems.push_back({{id, {double(id), 0}}, 1, "Nexus sector " + std::to_string(id), true});
        catalog.connections.push_back({id-1,id,1,true});
    }
    const GeneratedRegionEntry entry{fixtures::interstellar_entry, 1, 1, true, 1.0, 0.0, 0.0, {}};
    const auto regions = world.install_generated_region(catalog, {}, std::span{&entry, 1U});
    const auto region = [&](std::uint32_t key) -> const Simulation::GeneratedSystemRef& {
        const auto result = std::ranges::find(regions, key, &Simulation::GeneratedSystemRef::source_id);
        if (result == regions.end()) throw std::logic_error("strategy required region key missing");
        return *result;
    };
    const auto* beacon = world.find_beacon(region(1).beacon_id);
    const auto source = beacon->id;
    const auto relay = region(2).beacon_id;
    const auto destination = region(3).beacon_id;
    const auto phase = std::atan2(beacon->body.position.y, beacon->body.position.x);
    const auto carrier = fixtures::civilian_design(world, fixtures::CivilianModelRole::Hauler);
    const auto ship = world.spawn_model(fixtures::circular_placement(world, carrier,
        region(1).system_id, beacon->orbit.semi_major_axis, phase));
    world.set_ship_faction(ship, 1);
    const auto* survey_beacon = world.find_beacon(region(4).beacon_id);
    const auto survey_phase = std::atan2(survey_beacon->body.position.y, survey_beacon->body.position.x);
    const auto surveyor = fixtures::civilian_design(world, fixtures::CivilianModelRole::Scout);
    const auto scout = world.spawn_model(fixtures::circular_placement(world, surveyor,
        region(4).system_id, survey_beacon->orbit.semi_major_axis, survey_phase));
    world.set_ship_faction(scout, 2);
    world.set_ship_faction(world.active_spacecraft_id_value(), 3);
    CivilianTask survey{};
    survey.id = 1;
    survey.role = agents::Role::Scout;
    survey.objectives = {region(5).beacon_id};
    if (!agents.assign(scout, std::move(survey), survey_beacon->id))
        throw std::logic_error("strategy scout initialization");
    agents.configure_strategy(1);
    if (!agents.add_depot({source, source, 0}, 16, 32, 4, CargoKind::Propellant) ||
        !agents.add_depot({destination, destination, 0}, 0, 32, 8, CargoKind::Propellant))
        throw std::logic_error("strategy depot initialization");
    const auto* from = world.route_graph().find_node_by_beacon(source);
    const auto* to = world.route_graph().find_node_by_beacon(destination);
    for (const auto& edge : world.route_graph().edges()) {
        if (edge.from_node_id == from->id && edge.to_node_id == to->id && edge.departure_gate_id) {
            return {ship, scout, source, relay, destination, edge.id};
        }
    }
    throw std::logic_error("strategy shortcut missing");

}

} // namespace sim
