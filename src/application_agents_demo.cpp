#include <app/Application.hpp>
#include <sim/agent_simulation.hpp>

#include <algorithm>
#include <iostream>

int Application::run_agents_demo() {
    simulation_state.asteroids().clear();
    if (simulation_state.active_spacecraft().docked()) simulation_state.try_toggle_docking();
    const auto& beacons = simulation_state.active_star_system().navigation_beacons;
    const auto source = std::ranges::find(beacons, "Earth: beacon 1", &sim::NavigationBeacon::name);
    const auto target = std::ranges::find(beacons, "Saturn: beacon 1", &sim::NavigationBeacon::name);
    if (source == beacons.end() || target == beacons.end()) return 1;
    auto& ship = simulation_state.active_spacecraft();
    const auto id = ship.id;
    ship.body.position = ship.previous_position = source->body.position;
    ship.body.velocity = source->body.velocity;
    sim::AgentSimulation agents(simulation_state);
    if (!agents.assign(id, {1, agents::Role::Cargo, source->id, {target->id}}, source->id)) return 1;
    for (travel::Tick tick = 0; tick < 36000 && !agents.complete(id); ++tick) {
        agents.tick(tick);
        simulation_state.step(sim::constants::fixed_time_step, {});
        if (tick % travel::ticks_per_second == 0) {
            process_events();
            if (!window.isOpen()) return 1;
            follow_ship();
            render();
        }
    }
    const auto delivered = agents.complete(id);
    std::cout << "Agents demo: cargo ship " << id << (delivered ? " delivered" : " did not deliver") << '\n';
    window.close();
    return delivered ? 0 : 1;
}
