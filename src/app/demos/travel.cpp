#include "app/application.hpp"
#include "scenarios/lr5.hpp"

#include <algorithm>
#include <iostream>
#include <utility>

// Воспроизводит штатный предпросмотр/подтверждение и рисует фазы перелёта.
int Application::run_travel_demo() {
    auto fail = [](const char* reason) {
        std::cerr << "Travel demo: " << reason << '\n';
        return 1;
    };
    if (!presentation.lr5_demonstrations) return fail("profile has no Travel roles");
    scenarios::reset_lr5_at_beacon(simulation_state, simulation_state.seed(), scenarios::lr5_earth_beacon);
    refresh_session_beacon_labels();
    const auto& ship = simulation_state.active_spacecraft();
    const auto& beacons = simulation_state.active_star_system().navigation_beacons;
    const auto from = std::find_if(beacons.begin(), beacons.end(), [](const auto& beacon) {
        return beacon.id == scenarios::lr5_earth_beacon;
    });
    const auto to = std::find_if(beacons.begin(), beacons.end(), [](const auto& beacon) {
        return beacon.id == scenarios::lr5_saturn_beacon;
    });
    if (from == beacons.end() || to == beacons.end()) return fail("missing demo beacons");
    auto preview = simulation_state.preview_warp_routes_to_beacon(to->id, sim::RouteCostMode::Fast);
    if (!preview.success) return fail("preview failed");
    pending_routes = std::move(preview.routes);
    pending_target_beacon = to->id;
    const auto direct = std::find_if(pending_routes.begin(), pending_routes.end(), [](const auto& route) {
        return route.legs.size() == 1;
    });
    if (direct == pending_routes.end()) return fail("no explicit direct route");
    const auto chosen = direct->legs.front();
    select_pending_route(static_cast<std::size_t>(direct - pending_routes.begin()));
    follow_ship();
    render();
    const auto before = ship.warp_energy_j;
    confirm_pending_route();
    if (!ship.warp_drive.active()) return fail("confirmation did not start");
    const auto deadline = chosen.quote.metrics.duration + 40 * travel::ticks_per_second;
    for (travel::Tick i = 0; i < deadline && ship.warp_drive.execution.current_route_index == 0; ++i) {
        simulation_state.step(sim::constants::fixed_time_step, {});
        if (i % travel::ticks_per_second == 0) {
            process_events();
            if (!window.isOpen()) return fail("window closed before arrival");
            follow_ship();
            render();
        }
    }
    if (ship.warp_drive.execution.current_route_index != 1 || ship.warp_drive.execution.route.legs.front().edge != chosen.edge
        || ship.warp_energy_j != before - chosen.quote.metrics.use.energy_j) {
        return fail("arrival, exact edge or debit did not match");
    }
    follow_ship();
    render();
    std::cout << "Travel demo: arrived, EdgeId=" << chosen.edge.value
              << ", energy_j=" << chosen.quote.metrics.use.energy_j << '\n';
    window.close();
    return 0;
}
