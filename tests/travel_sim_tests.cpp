#include "sim/Simulation.hpp"

#include "graph_test_support.hpp"

#include <algorithm>

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        sim::RouteGraph graph;
        graph.add_node({10, 100});
        graph.add_node({20, 200});
        sim::RouteEdge slow;
        slow.from_node_id = 10;
        slow.to_node_id = 20;
        slow.estimated_time = 9;
        graph.add_edge(slow);
        auto faster = slow;
        faster.estimated_time = 1;
        graph.add_edge(faster);
        const auto alternatives = sim::RoutePlanner{}.find_routes(graph, 10, 20, sim::RouteCostMode::Fast, 2);
        expect(alternatives.size() == 2 && alternatives[0].beacon_ids == alternatives[1].beacon_ids
            && alternatives[0].legs[0].edge == graph.edges()[1].id,
            "production adapter disambiguates identical beacon pairs by exact EdgeId");

        expect(graph.set_edge_snapshot(graph.edges()[1].id, true, true, 100000.0),
            "apply actor-specific hazard to an edge snapshot");
        const auto safer = sim::RoutePlanner{}.find_routes(graph, 10, 20, sim::RouteCostMode::Safe, 2);
        expect(safer.size() == 2 && safer.front().legs.front().edge == graph.edges()[0].id &&
            safer.back().legs.front().quote.metrics.duration == alternatives.front().legs.front().quote.metrics.duration &&
            safer.back().legs.front().quote.metrics.use.energy_j ==
                alternatives.front().legs.front().quote.metrics.use.energy_j,
            "context changes order but does not change physical time or energy");

        sim::Simulation simulation(871);
        simulation.asteroids().clear();
        if (simulation.active_spacecraft().docked()) simulation.try_toggle_docking();
        const auto& beacons = simulation.active_star_system().navigation_beacons;
        const auto earth = std::ranges::find_if(beacons, [](const auto& b) { return b.name == "Earth: beacon 1"; });
        const auto saturn = std::ranges::find_if(beacons, [](const auto& b) { return b.name == "Saturn: beacon 1"; });
        expect(earth != beacons.end() && saturn != beacons.end(), "Solar demo beacons present");
        auto& ship = simulation.active_spacecraft();
        const auto ship_id = ship.id;
        ship.body.position = earth->body.position;
        ship.previous_position = earth->body.position;
        ship.body.velocity = earth->body.velocity;
        const auto routes = simulation.preview_warp_routes_to_beacon(saturn->id, sim::RouteCostMode::Fast);
        if (!routes.success) std::cerr << routes.error << '\n';
        expect(routes.success, "production preview");
        const auto direct = std::ranges::find_if(routes.routes, [](const auto& route) { return route.legs.size() == 1; });
        expect(direct != routes.routes.end(), "preview includes explicit direct corridor");
        const auto& selected = direct->legs.front();
        expect(selected.quote.metrics.use.energy_j > 0, "corridor consumes warp charge, not thrust fuel");
        expect(simulation.set_warp_edge_status(selected.edge, false, true), "can close explicit edge");
        const double initial = ship.warp_energy_j;
        expect(!simulation.start_warp_route(*direct).success && ship.warp_energy_j == initial,
            "stale preview is refused without debit");
        expect(simulation.set_warp_edge_status(selected.edge, true, true), "edge reopens");
        expect(simulation.start_warp_route(*direct).success, "start through production API");
        expect(simulation.cancel_warp_route() && ship.warp_energy_j == initial, "pre-entry cancel");
        expect(simulation.start_warp_route(*direct).success, "restart through production API");
        auto step = [&] { simulation.step(sim::constants::fixed_time_step, {}); };
        for (int i = 0; i < 2400 && ship.warp_drive.state != sim::WarpState::Transit; ++i) step();
        expect(ship.warp_drive.state == sim::WarpState::Transit && ship.warp_drive.transit_id != 0,
            "admitted to explicit corridor");
        expect(ship.warp_energy_j == initial - selected.quote.metrics.use.energy_j
            && ship.warp_drive.transit_ticks == selected.quote.metrics.duration, "one debit and quoted duration");
        expect(!simulation.cancel_warp_route(), "no cancellation after acceptance");
        expect(simulation.set_warp_edge_status(selected.edge, false, false), "closure after acceptance");
        for (travel::Tick i = 1; i < selected.quote.metrics.duration; ++i) step();
        expect(simulation.tick() == ship.warp_drive.admitted_tick + selected.quote.metrics.duration - 1
            && ship.warp_drive.state == sim::WarpState::Transit, "no early arrival");
        const auto active_transit = ship.warp_drive.transit_id;
        const auto neighbor = std::ranges::find_if(simulation.spacecrafts(), [&](const auto& candidate) {
            return candidate.id != ship.id && candidate.alive();
    });
        expect(neighbor != simulation.spacecrafts().end(), "exit blocker available");
        auto* blocker = simulation.find_spacecraft(neighbor->id);
        blocker->docking.reset();
        blocker->current_system_id = ship.current_system_id;
        const auto direction = (saturn->body.position - earth->body.position).normalized();
        blocker->body.position = saturn->body.position + direction * saturn->safe_exit_radius;
        blocker->previous_position = blocker->body.position;
        blocker->body.velocity = saturn->body.velocity;
        for (int retry = 0; retry < 3; ++retry) {
            blocker->body.position = saturn->body.position + direction * saturn->safe_exit_radius;
            blocker->previous_position = blocker->body.position;
            blocker->body.velocity = saturn->body.velocity;
            step();
            expect(ship.warp_drive.state == sim::WarpState::Transit
                && ship.warp_drive.transit_id == active_transit
                && ship.warp_drive.issue == sim::WarpIssue::WaitingExit
                && ship.warp_energy_j == initial - selected.quote.metrics.use.energy_j,
                "unsafe exit retries under original transit and does not charge");
        }
        blocker->body.position += sim::Vec2{10000.0, 0.0};
        blocker->previous_position = blocker->body.position;
        step();
        expect(ship.warp_drive.current_route_index == 1 && ship.id == ship_id
            && ship.warp_energy_j == initial - selected.quote.metrics.use.energy_j,
            "admitted segment arrives once with original ship and unchanged debit");
        expect((ship.body.position - saturn->body.position).length() <= saturn->safe_exit_radius + 100.0,
            "actual exit at selected endpoint");

        sim::Simulation reroute(871);
        reroute.asteroids().clear();
        if (reroute.active_spacecraft().docked()) reroute.try_toggle_docking();
        auto& traveler = reroute.active_spacecraft();
        const auto* departure = reroute.find_beacon(earth->id);
        expect(departure != nullptr, "same seeded demo");
        traveler.body.position = departure->body.position;
        traveler.previous_position = traveler.body.position;
        traveler.body.velocity = departure->body.velocity;
        const auto open = reroute.preview_warp_routes_to_beacon(saturn->id, sim::RouteCostMode::Fast);
        expect(open.success, "second preview exists");
        const auto original = std::ranges::find_if(open.routes, [](const auto& route) { return route.legs.size() == 1; });
        expect(original != open.routes.end() && reroute.start_warp_route(*original).success, "start before closure");
        const auto closed = original->legs[0].edge;
        for (int i = 0; i < 2400 && traveler.warp_drive.state != sim::WarpState::Opening; ++i)
            reroute.step(sim::constants::fixed_time_step, {});
        expect(traveler.warp_drive.state == sim::WarpState::Opening, "opening phase reached before closure");
        const auto opening_ticks = travel::duration_ticks(traveler.warp_drive.opening_duration).value();
        while (traveler.warp_drive.phase_ticks + 1 < opening_ticks)
            reroute.step(sim::constants::fixed_time_step, {});
        const auto paused_phase = traveler.warp_drive.phase_ticks;
        reroute.step(0, {});
        expect(traveler.warp_drive.phase_ticks == paused_phase, "pause does not advance travel");

        expect(reroute.set_warp_edge_status(closed, false, true), "closure before acceptance");
        const double before_replan = traveler.warp_energy_j;
        for (int i = 0; i < 2400 && traveler.warp_drive.active()
            && traveler.warp_drive.route.legs[0].edge == closed; ++i) {
            reroute.step(sim::constants::fixed_time_step, {});
        }
        expect(traveler.warp_drive.active() && traveler.warp_drive.route.legs[0].edge != closed
            && traveler.warp_drive.route.beacon_ids.back() == saturn->id, "remaining route replanned");
        expect(traveler.warp_energy_j == before_replan, "rejected first segment not debited");

        sim::Simulation factions_sim(871);
        factions_sim.asteroids().clear();
        if (factions_sim.active_spacecraft().docked()) factions_sim.try_toggle_docking();
        auto& citizen = factions_sim.active_spacecraft();
        const auto* start = factions_sim.find_beacon(earth->id);
        citizen.body.position = start->body.position;
        citizen.previous_position = start->body.position;
        citizen.body.velocity = start->body.velocity;
        const auto public_routes = factions_sim.preview_warp_routes_to_beacon(saturn->id, sim::RouteCostMode::Fast);
        expect(public_routes.success && public_routes.routes.front().legs.size() == 1, "public direct route");
        const auto direct_route = public_routes.routes.front();
        const auto direct_edge = direct_route.legs.front().edge;
        factions_sim.set_ship_faction(citizen.id, 1);
        factions_sim.set_edge_policy(direct_edge, {factions::AccessPolicy::OwnerOnly, 2});
        factions_sim.diplomacy().set_relationship(1, 2, 100);
        const auto other_routes = factions_sim.preview_warp_routes_to_beacon(saturn->id, sim::RouteCostMode::Fast);
        expect(other_routes.success && other_routes.routes.front().legs.front().edge != direct_edge,
            "positive relationship cannot open owner-only edge");
        factions_sim.set_ship_faction(citizen.id, 2);
        expect(factions_sim.start_warp_route(direct_route).success, "owner can start existing quote");
        for (int i = 0; i < 2400 && citizen.warp_drive.state != sim::WarpState::Opening; ++i)
            factions_sim.step(sim::constants::fixed_time_step, {});
        expect(citizen.warp_drive.state == sim::WarpState::Opening, "reached live entry check");
        const double before_refusal = citizen.warp_energy_j;
        factions_sim.set_edge_policy(direct_edge, {factions::AccessPolicy::Closed, 2});
        for (int i = 0; i < 2400 && citizen.warp_drive.active() &&
            citizen.warp_drive.route.legs.front().edge == direct_edge; ++i)
            factions_sim.step(sim::constants::fixed_time_step, {});
        expect(citizen.warp_drive.active() && citizen.warp_drive.route.legs.front().edge != direct_edge
            && citizen.warp_energy_j == before_refusal, "revocation repairs route before debit");
        expect(factions_sim.cancel_warp_route(), "cancel not-yet-admitted alternative");
        factions_sim.set_edge_policy(direct_edge, {factions::AccessPolicy::OwnerOnly, 2});
        expect(factions_sim.start_warp_route(direct_route).success, "restored explicit grant");
        for (int i = 0; i < 2400 && citizen.warp_drive.state != sim::WarpState::Transit; ++i)
            factions_sim.step(sim::constants::fixed_time_step, {});
        expect(citizen.warp_drive.state == sim::WarpState::Transit, "admitted before later revocation");
        const double after_admission = citizen.warp_energy_j;
        factions_sim.set_edge_policy(direct_edge, {factions::AccessPolicy::Closed, 2});
        for (travel::Tick i = 0, deadline = citizen.warp_drive.transit_ticks + 2400;
            i < deadline && citizen.warp_drive.state == sim::WarpState::Transit; ++i)
            factions_sim.step(sim::constants::fixed_time_step, {});
        expect(citizen.warp_drive.current_route_index == 1 && citizen.warp_energy_j == after_admission,
            "revocation cannot interrupt accepted transit or charge a second time");
    });
}
