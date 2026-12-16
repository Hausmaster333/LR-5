#include "app/Application.hpp"

#include "worldgen/connectivity.hpp"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <utility>

int Application::run_world_demo(const std::filesystem::path& catalog_path) {
    const auto fail = [](const char* reason) {
        std::cerr << "World demo: " << reason << '\n';
        return 1;
    };
    std::ifstream catalog(catalog_path);
    if (!catalog) return fail("catalog could not be opened");
    const auto region = worldgen::generate(worldgen::load_catalog(catalog), {44, 7, 4, 1, 7});
    const auto connectivity = worldgen::analyze(region);
    const auto installed = simulation_state.install_generated_region(region);
    if (installed.size() < 3) return fail("catalog needs three linked systems");
    auto& ship = simulation_state.active_spacecraft();
    if (ship.docked()) simulation_state.try_toggle_docking();
    simulation_state.asteroids().clear();
    const auto& beacons = simulation_state.active_star_system().navigation_beacons;
    const auto entry = std::ranges::find(beacons, sim::NavigationBeaconType::Interstellar,
        &sim::NavigationBeacon::type);
    if (entry == beacons.end()) return fail("entry beacon unavailable");
    ship.body.position = ship.previous_position = entry->body.position;
    ship.body.velocity = entry->body.velocity;
    const auto fly = [&](sim::RoutePreviewResult preview, std::uint32_t expected_system) {
        if (!preview.success || preview.routes.empty()) return false;
        pending_routes = std::move(preview.routes);
        pending_target_beacon = pending_routes.front().beacon_ids.back();
        select_pending_route(0);
        follow_ship();
        render();
        confirm_pending_route();
        if (!ship.warp_drive.active()) return false;
        constexpr auto frequency = travel::ticks_per_second;
        for (travel::Tick i = 0; i < 40 * frequency && ship.warp_drive.active(); ++i) {
            simulation_state.step(sim::constants::fixed_time_step, {});
            if (i % frequency == 0) {
                process_events();
                if (!window.isOpen()) return false;
                follow_ship();
                render();
            }
        }
        return ship.current_system_id == expected_system && !ship.warp_drive.active();
    };
    if (!fly(simulation_state.preview_warp_routes_to_beacon(installed[0].beacon_id), installed[0].system_id))
        return fail("entry gate flight failed");
    const auto fixed = simulation_state.preview_warp_routes_to_beacon(installed[1].beacon_id);
    if (!fixed.success || fixed.routes.front().legs.empty()) return fail("generated gate missing");
    if (!simulation_state.set_warp_edge_status(fixed.routes.front().legs.front().edge, false, true))
        return fail("gate closure failed");
    const auto edge_count = simulation_state.route_graph().edges().size();
    if (!fly(simulation_state.preview_hybrid_warp(installed[2].beacon_id, {{0, 1, 1}, {5, 5, 2000}}),
            installed[2].system_id)
        || simulation_state.route_graph().edges().size() != edge_count)
        return fail("free warp must arrive without adding a persistent edge");
    std::cout << "World demo: arrived, seed=" << region.seed << ", systems=" << region.systems.size()
              << ", weak=" << connectivity.weak_components << ", strong=" << connectivity.strong_components
              << ", bridges=" << connectivity.bridges.size() << ", free_warp=1\n";
    window.close();
    return 0;
}
