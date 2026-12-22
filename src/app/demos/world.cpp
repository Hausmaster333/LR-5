#include "scenarios/lr5.hpp"
#include "app/application.hpp"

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
    if (!presentation.lr5_demonstrations) return fail("profile has no World roles");
    scenarios::reset_lr5_at_beacon(simulation_state, simulation_state.seed(), scenarios::lr5_interstellar_entry);
    refresh_session_beacon_labels();
    const auto* entry = simulation_state.find_beacon(scenarios::lr5_interstellar_entry);
    if (!entry || entry->type != sim::NavigationBeaconType::Interstellar)
        return fail("LR-5 entry beacon unavailable");
    const auto entry_id = entry->id;
    const sim::GeneratedRegionEntry entry_spec{entry_id, 7, 10, true, 1.0, 0.0, 0.0, {}};
    for (const auto id : {10U, 20U, 30U}) {
        if (std::ranges::none_of(region.systems, [id](const auto& item) { return item.location.id == id; }))
            return fail("LR-5 demo requires catalog references 10, 20 and 30");
    }
    const auto installed = simulation_state.install_generated_region(region, {}, std::span{&entry_spec, 1U});
    const auto system_ref = [&](std::uint32_t source) -> const sim::Simulation::GeneratedSystemRef& {
        return *std::ranges::find(installed, source, &sim::Simulation::GeneratedSystemRef::source_id);
    };
    const auto& ship = simulation_state.active_spacecraft();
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
    if (!fly(simulation_state.preview_warp_routes_to_beacon(system_ref(10).beacon_id), system_ref(10).system_id))
        return fail("entry gate flight failed");
    const auto fixed = simulation_state.preview_warp_routes_to_beacon(system_ref(20).beacon_id);
    if (!fixed.success || fixed.routes.front().legs.empty()) return fail("generated gate missing");
    if (!simulation_state.set_warp_edge_status(fixed.routes.front().legs.front().edge, false, true))
        return fail("gate closure failed");
    const auto edge_count = simulation_state.route_graph().edges().size();
    if (!fly(simulation_state.preview_hybrid_warp(system_ref(30).beacon_id, {{0, 1, 1}, {5, 5, 2000}}),
            system_ref(30).system_id)
        || simulation_state.route_graph().edges().size() != edge_count)
        return fail("free warp must arrive without adding a persistent edge");
    std::cout << "World demo: arrived, seed=" << region.seed << ", systems=" << region.systems.size()
              << ", weak=" << connectivity.weak_components << ", strong=" << connectivity.strong_components
              << ", bridges=" << connectivity.bridges.size() << ", free_warp=1\n";
    window.close();
    return 0;
}
