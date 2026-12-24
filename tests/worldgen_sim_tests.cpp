#include "world_geometry_fixture.hpp"
#include "scenarios/lr5.hpp"
#include "scenarios/lr5_roles.hpp"
#include "sim/simulation.hpp"
#include "worldgen/world.hpp"

#include "graph_test_support.hpp"

#include <algorithm>
#include <sstream>

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        std::istringstream catalog("id,galaxy,x,y,name\n10,7,0,0,Demo A\n20,7,3,4,Demo B\n30,7,9,4,Demo C\n");
        const auto region = worldgen::generate(worldgen::load_catalog(catalog), {44, 7, 0, 0, 7});
        auto simulator = scenarios::make_lr5_simulation(44);
        sim::WorldGeometryFixture::clear_asteroids(simulator);
        if (simulator.active_spacecraft().docked()) simulator.try_toggle_docking();
        auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(simulator);
        const auto& beacons = simulator.active_star_system().navigation_beacons;
        const auto start = std::ranges::find(beacons, scenarios::lr5_interstellar_entry, [](const auto& object) -> decltype(auto) { return (object.id); });
        expect(start != beacons.end(), "entry beacon available");
        const auto start_position = start->body.position;
        const auto start_velocity = start->body.velocity;
        const sim::GeneratedRegionEntry entry_spec{start->id, 7, 10, true, 1.0, 0.0, 0.0, {}};
        const auto refs = simulator.install_generated_region(region, {}, std::span{&entry_spec, 1U});
        expect(refs.size() == 3, "generated systems installed");
        ship.body.position = ship.previous_position = start_position;
        ship.body.velocity = start_velocity;
        const auto entry = simulator.preview_warp_routes_to_beacon(refs[0].beacon_id);
        expect(entry.success && simulator.start_warp_route(entry.routes.front()).success, "enter region through explicit gate");
        const auto step = [&] { simulator.step(sim::constants::fixed_time_step, {}); };
        for (int i = 0; i < 3600 && ship.warp_drive.active(); ++i) step();
        expect(ship.current_system_id == refs[0].system_id && ship.warp_drive.execution.state == sim::WarpState::Idle,
            "arrived at generated system");
        const auto fixed = simulator.preview_warp_routes_to_beacon(refs[1].beacon_id);
        expect(fixed.success && fixed.routes.front().legs.size() == 1, "normal route uses generated gate");
        expect(simulator.set_warp_edge_status(fixed.routes.front().legs[0].edge, false, true),
            "delivery scenario closes explicit gate");
        expect(!simulator.preview_warp_routes_to_beacon(refs[1].beacon_id).success, "closed gate removes route");
        const auto size = simulator.route_graph().edges().size();
        const auto warp = simulator.preview_hybrid_warp(refs[2].beacon_id, {{0, 1, 1}, {5, 5, 2000}});
        expect(warp.success && warp.routes.front().legs.size() == 2 && warp.routes.front().implicit_at(0) != nullptr
            && warp.routes.front().implicit_at(1) == nullptr, "on-demand free warp alternative");
        const double before = ship.warp_energy_j;
        expect(simulator.start_warp_route(warp.routes.front()).success, "reuse M2 executor");
        for (int i = 0; i < 3600 && ship.warp_drive.active(); ++i) step();
        expect(ship.current_system_id == refs[2].system_id && ship.warp_energy_j == before - 10000,
            "implicit route executed and energy debited");
        expect(simulator.route_graph().edges().size() == size, "free warp never materializes persistent edge");
    });
}
