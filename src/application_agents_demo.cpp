#include <app/Application.hpp>
#include <sim/agent_simulation.hpp>
#include <sim/scaling_scenario.hpp>

#include <algorithm>
#include <iostream>

int Application::run_agents_demo(bool scale, bool pan) {
    if (!scale) simulation_state.asteroids().clear();
    simulation_state.enable_station_asteroid_fields(scale);
    if (simulation_state.active_spacecraft().docked()) simulation_state.try_toggle_docking();
    const auto& beacons = simulation_state.active_star_system().navigation_beacons;
    const auto source = std::ranges::find(beacons, "Earth: beacon 1", &sim::NavigationBeacon::name);
    const auto target = std::ranges::find(beacons, "Saturn: beacon 1", &sim::NavigationBeacon::name);
    if (source == beacons.end() || target == beacons.end()) return 1;
    auto& ship = simulation_state.active_spacecraft();
    const auto id = ship.id;
    ship.body.position = ship.previous_position = source->body.position;
    ship.body.velocity = source->body.velocity;
    sim::AgentSimulation agents(simulation_state, scale ? sim::CivilianSchedule{24, true, true} : sim::CivilianSchedule{});
    if (!agents.assign(id, {1, agents::Role::Cargo, source->id, {target->id}}, source->id)) return 1;
    for (travel::Tick tick = 0; tick < 36000 && !agents.complete(id); ++tick) {
        agents.tick(simulation_state.tick());
        simulation_state.step(sim::constants::fixed_time_step, {});
        if (tick % travel::ticks_per_second == 0) {
            process_events();
            if (!window.isOpen()) return 1;
            follow_ship();
            if (pan) {
                const auto direction = tick % (2 * travel::ticks_per_second) == 0 ? 1.0 : -1.0;
                camera.position += sim::Vec2{direction * 50'000.0, 0.0};
            }
            render();
        }
    }
    const auto delivered = agents.complete(id);
    std::cout << "Agents demo: cargo ship " << id << (delivered ? " delivered" : " did not deliver") << '\n';
    if (scale) {
        const auto stats = agents.stats();
        std::uint64_t ids = 0;
        for (const auto& asteroid : simulation_state.asteroids()) ids = ids * 131 + asteroid.id;
        std::cout << "Scale demo: tick=" << simulation_state.tick()
                  << ", detailed=" << stats.detailed
                  << ", aggregate=" << stats.aggregate
                  << ", deferred=" << stats.deferred
                  << ", asteroid_ids=" << ids
                  << ", system=" << ship.current_system_id
                  << ", fuel=" << ship.fuel_mass
                  << ", energy=" << ship.warp_energy_j << '\n';
        if (!stats.deferred) return 1;
    }
    window.close();
    return delivered ? 0 : 1;
}

int Application::run_populated_scale_demo() {
    simulation_state.enable_isolated_coasting(true);
    sim::AgentSimulation agents(simulation_state, {24, true, true});
    const auto ships = sim::populate_scale_world(simulation_state, agents, 24, 8);
    for (unsigned i = 0; i < 360; ++i) {
        agents.tick(simulation_state.tick());
        simulation_state.step(sim::constants::fixed_time_step, {});
        if (i % 60 == 0) {
            process_events();
            if (!window.isOpen()) return 1;
            const auto* viewed = simulation_state.find_spacecraft(ships[(i / 60) % ships.size()]);
            camera.position = viewed->body.position;
            camera.viewed_system_id = viewed->current_system_id;
            render();
        }
    }
    const auto done = std::ranges::count_if(ships, [&](auto id) { return agents.complete(id); });
    std::cout << "Populated scale demo: zones=24, ships=" << ships.size()
              << ", complete=" << done
              << ", tick=" << simulation_state.tick()
              << ", decision_entries=" << agents.stats().selected
              << ", coast_steps=" << simulation_state.coast_steps() << '\n';
    window.close();
    return static_cast<std::size_t>(done) == ships.size() && simulation_state.coast_steps() > 0 ? 0 : 1;
}
