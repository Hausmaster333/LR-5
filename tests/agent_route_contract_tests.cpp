#include "world_geometry_fixture.hpp"
#include "gate_fixture.hpp"
#include <sim/agents/agent_simulation.hpp>
#include <iostream>

namespace sim {
struct AgentRouteTestAccess {
    static void center(GateFixture &f, unsigned n, sim::SpacecraftWrite &ship) {
        auto *b = f.world.find_beacon(f.systems.at(n).beacon_id);
        ship.body.position = ship.previous_position = b->body.position;
        ship.body.velocity = b->body.velocity;
    }
    static graph::EdgeId arc(const GateFixture &f, unsigned from, unsigned to) {
        const auto &g = f.world.route_graph();
        auto a = g.find_node_by_beacon(f.systems[from].beacon_id)->id;
        auto b = g.find_node_by_beacon(f.systems[to].beacon_id)->id;
        for (const auto id : g.outgoing_edges(a))
            if (g.find_edge(id)->to_node_id == b)
                return id;
        throw std::runtime_error("no arc");
    }
    static void knowledge_and_budget() {
        using graph_tests::expect;
        GateFixture f;
        auto &w = f.world;
        const auto a = f.add(0), b = f.add(0, 0.0001);
        auto &ship = *sim::WorldGeometryFixture::find_ship_for_setup(w, a);
        center(f, 0, ship);
        const auto start = f.systems[0].beacon_id, target = f.systems[2].beacon_id;
        const auto edge = arc(f, 0, 2), remote = arc(f, 1, 2);
        sim::WorldGeometryFixture::set_edge_cost(w, arc(f, 0, 2), 1);
        sim::WorldGeometryFixture::set_edge_cost(w, arc(f, 0, 1), 50);
        sim::WorldGeometryFixture::set_edge_cost(w, arc(f, 1, 2), 50);
        w.set_ship_faction(a, 1);
        w.set_ship_faction(b, 2);
        w.set_edge_policy(edge, {factions::AccessPolicy::OwnerOnly, 1});
        sim::HierarchicalNavigation hierarchy;
        sim::HierarchyResult ar, br, again;
        const auto allowed = w.preview_hierarchical_for_ship(a, start, target, hierarchy, &ar);
        const auto denied = w.preview_hierarchical_for_ship(b, start, target, hierarchy, &br);
        const auto switched = w.preview_hierarchical_for_ship(a, start, target, hierarchy, &again);
        std::cout << "live allowed=" << allowed.success << " forbidden shortcut=" << denied.success
                  << " route lengths=" << ar.edges.size() << "," << br.edges.size() << "\n";
        expect(allowed.success && denied.success && switched.success && ar.edges.front() == edge &&
                   br.edges.size() == 2 && again.edges == ar.edges && !br.snapshot_reused && !again.snapshot_reused,
               "T39 live authority per ship");
        const auto build = [&](unsigned ship_id, std::uint64_t context) {
            sim::HierarchySnapshot s;
            const auto actual = w.live_navigation_for_ship(ship_id);
            s.revision = w.route_graph().revision();
            s.context = context;
            for (const auto &n : actual.nodes())
                s.nodes.push_back({n.id, w.find_star_system_for_beacon(n.beacon_id)->id});
            for (const auto &e : actual.edges())
                if (e.available && e.access_allowed) {
                    const auto quote = travel::TravelModel::estimate(
                        sim::travel_link(e), sim::travel_profile(sim::RouteCostMode::EarliestArrival));
                    if (quote)
                        s.edges.push_back(
                            {e.id, e.from_node_id, e.to_node_id, static_cast<double>(quote->metrics.duration)});
                }
            return s;
        };
        const auto one_snapshot = build(a, 0);
        const auto two_snapshot = build(b, 0);
        const auto from = w.route_graph().find_node_by_beacon(start)->id,
                   to = w.route_graph().find_node_by_beacon(target)->id;
        expect(one_snapshot.revision == two_snapshot.revision && one_snapshot.context == two_snapshot.context,
               "T39 exact equal-cache-key fixture");
        auto first = hierarchy.find(one_snapshot, from, to);
        auto second = hierarchy.find(two_snapshot, from, to);
        expect(first.edges.front() == edge && second.edges.size() == 2 && !second.snapshot_reused,
               "T39 contents protect even same revision/context");
        sim::AgentSimulation controller(w);
        expect(controller.assign(a, {13, agents::Role::Scout, 0, {target}}, start) &&
                   controller.assign(b, {14, agents::Role::Scout, 0, {target}}, start),
               "T39 fixture");
        auto one = *controller.runtime.agents().find(a);
        auto two = *controller.runtime.agents().find(b);
        controller.apply_events(0);
        auto own = controller.observe(one, 0);
        controller.observe(two, 0);
        expect(own.has_value() && !controller.missions.at(b).knowledge.known_edge_policy.at(edge.value).first, "T39 own rights");
        one.goal = 100;
        auto p = controller.plan(one, *own, *one.goal, 128);
        expect(p.status == search::SearchStatus::Found && one.plan.replace(std::move(p.path)), "T12 genuine plan");
        auto issued = one.plan.issue();
        expect(issued && issued->action.kind == agents::ActionKind::Travel && issued->action.route.front().edge == edge,
               "T12 actual shortcut");
        auto m = controller.missions.at(a);
        m.execution.pending = *issued;
        w.set_edge_policy(edge, {factions::AccessPolicy::OwnerOnly, 2});
        const auto refusal = w.start_warp_route_for_ship(a, allowed.routes.front());
        expect(!refusal.success && refusal.issue == sim::WarpIssue::AccessDenied, "T39 actual admission refusal");
        controller.learn_refusal(a, m, refusal.issue);
        expect(m.knowledge.denied_access.contains(edge.value) && !controller.missions.at(b).knowledge.denied_access.contains(edge.value),
               "T39 personal refusal");
        expect(w.set_warp_edge_status(edge, false, false) && w.set_warp_edge_status(remote, false, false),
               "T39 closed edges");
        sim::WorldGeometryFixture::set_radar_for_setup(f.world, ship.id, 0);
        ship.body.position.x += 1; // В зоне допуска, но маяк вне нулевого локального радара.
        controller.apply_events(1);
        controller.observe(one, 1);
        expect(one.navigation.known(edge, 1, 360).last_status == agents::GateStatus::Closed &&
                   one.navigation.known(remote, 1, 360).last_status != agents::GateStatus::Closed &&
                   controller.knowledge_graph(two, true).find_edge(edge)->available,
               "T39 only actor's urgent subscription observed");
        expect(w.set_warp_edge_status(remote, true, true), "T12 allow real detour");
        controller.apply_events(2);
        controller.observe(one, 2);
        const auto revision = m.progress.revision, graph = w.route_graph().revision();
        std::size_t small = 1;
        expect(controller.start_segment(a, m, small) && m.execution.deferred_navigation &&
                   one.last_plan_status == search::SearchStatus::BudgetExceeded && small == 0 &&
                   !ship.warp_drive.active(),
               "T12 residual deferred within allowance");
        std::size_t larger = 128;
        expect(controller.start_segment(a, m, larger) && larger < 128 && ship.warp_drive.active() &&
                   m.execution.pending->action.route.front().edge != edge && m.progress.revision == revision &&
                   graph == w.route_graph().revision(),
               "T12 larger budget starts real repaired route on unchanged snapshot");
        std::cout << "T12 PASS 1 then " << 128 - larger << " expansions budget during route recovery\n";
        expect(w.set_warp_edge_status(edge, true, true), "T39 identical EdgeId reopening");
        w.set_edge_policy(edge, {factions::AccessPolicy::OwnerOnly, 1});
        sim::WorldGeometryFixture::set_radar_for_setup(f.world, ship.id, 100); // Реальное локальное обновление ранее отвергнутого EdgeId.
        controller.apply_events(3);
        controller.observe(one, 3);
        expect(one.navigation.known(edge, 3, 360).last_status == agents::GateStatus::Open &&
                   !m.knowledge.denied_access.contains(edge.value),
               "T39 same ID reopened and clears refusal");
        std::cout
            << "T39 PASS equal-key divergent rights, actor switch, private refusal, residual closure and reopening\n";
    }
    static void fractions() {
        using graph_tests::expect;
        GateFixture f;
        auto &w = f.world;
        const auto id = f.add(0);
        auto &ship = *sim::WorldGeometryFixture::find_ship_for_setup(w, id);
        center(f, 0, ship);
        const auto a = f.systems[0].beacon_id, b = f.systems[1].beacon_id, c = f.systems[2].beacon_id;
        for (const auto& [from, to, energy, time] :
             {std::tuple{0U, 2U, 9.25, 1.0}, std::tuple{0U, 1U, 2.25, 3.0}, std::tuple{1U, 2U, 2.25, 3.0}}) {
            sim::WorldGeometryFixture::set_edge_cost(w, arc(f, from, to), time, energy);
        }
        ship.set_warp_energy(6);
        sim::HierarchicalNavigation hierarchy;
        sim::HierarchyResult witness;
        const auto offer = w.preview_hierarchical_for_ship(id, a, c, hierarchy, &witness);
        expect(offer.success && offer.routes.front().beacon_ids == std::vector{a, b, c} &&
                   offer.search.hierarchy_refusal == sim::RouteRefusal::HierarchyUnpayable &&
                   offer.search.expanded >= witness.abstract_expanded,
               "T27 payable two-leg fallback retains reason and work");
        expect(!w.preview_hierarchical_for_ship(id, a, c, hierarchy, nullptr, travel::Resources{24000, 5}).success,
               "T27 conservative reservation fails at 5");
        const auto &route = offer.routes.front();
        expect(route.legs[0].quote.metrics.use.energy_j == 2.25 && route.legs[1].quote.metrics.use.energy_j == 2.25 &&
                   w.start_warp_route_for_ship(id, route).success,
               "T27 actual dispatch");
        bool first = false, second = false;
        for (unsigned i = 0; i < 5000 && ship.warp_drive.active(); ++i) {
            f.step();
            if (ship.warp_drive.execution.state != sim::WarpState::Transit)
                continue;
            if (!ship.warp_drive.execution.current_route_index) {
                expect(ship.warp_energy_j == 3.75, "T27 first exact charge");
                first = true;
            } else {
                expect(ship.warp_energy_j == 1.5, "T27 second exact charge");
                second = true;
            }
        }
        expect(first && second && ship.current_system_id == f.systems[2].system_id && ship.warp_energy_j == 1.5,
               "T27 physical double arrival");
        std::cout << "T27 PASS fallback reserve 6, actual energy 6→3.75→1.50 on two admissions\n";
    }
};
} // namespace sim
int main(int argc, char **argv) {
    return graph_tests::run([&] {
        if (argc == 1 || std::string(argv[1]) == "12-39")
            sim::AgentRouteTestAccess::knowledge_and_budget();
        if (argc == 1 || std::string(argv[1]) == "27")
            sim::AgentRouteTestAccess::fractions();
    });
}
