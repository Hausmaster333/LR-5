#include "scenarios/lr5.hpp"
#include "graph_test_support.hpp"
#include <scenarios/lr5_roles.hpp>
#include <sim/simulation.hpp>
#include <worldgen/world.hpp>

#include <algorithm>
#include <stdexcept>

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        worldgen::World region;
        region.systems = {{{10, {0, 0}}, 7, "same name", false}, {{20, {1, 0}}, 7, "same name", false}};
        region.connections = {{10,20,1,true}};
        const auto source = scenarios::lr5_interstellar_entry;
        auto world = scenarios::make_lr5_simulation(42);
        const auto generation = world.session_generation();
        const auto* old_node = world.route_graph().find_node_by_beacon(source);
        const auto pre_count = world.route_graph().outgoing_edges(old_node->id).size();
        const auto autonomous = world.install_generated_region(region);
        expect(world.route_graph().outgoing_edges(world.route_graph().find_node_by_beacon(source)->id).size() == pre_count,
            "standalone import does not add hidden bridges");
        const auto edge_count = world.route_graph().edges().size();
        const auto revision = world.route_graph().revision();
        const sim::GeneratedRegionEntry invalid{source, 7, 999, true, 1, 0, 0, {}};
        bool rejected = false;
        try {
            world.install_generated_region(region, {}, std::span{&invalid, 1U});
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        expect(rejected && edge_count == world.route_graph().edges().size() && revision == world.route_graph().revision() &&
            world.session_generation() == generation, "invalid explicit entry keeps graph and session intact");
        const sim::GeneratedRegionEntry one_way{source, 7, 10, false, 1, 0, 0, {}};
        const auto one_way_refs = world.install_generated_region(region, {}, std::span{&one_way, 1U});
        const auto& graph = world.route_graph();
        const auto old_origin = graph.find_node_by_beacon(source)->id;
        const auto added_target = graph.find_node_by_beacon(one_way_refs.front().beacon_id)->id;
        expect(std::ranges::any_of(graph.outgoing_edges(old_origin), [&](auto id) {
            return graph.find_edge(id)->to_node_id == added_target;
        }) && std::ranges::none_of(graph.outgoing_edges(added_target), [&](auto id) {
            return graph.find_edge(id)->to_node_id == old_origin;
        }), "A29 directed import has no reverse gate");
        for (bool reverse_order : {false,true}) {
            if (reverse_order) std::ranges::reverse(region.systems);
            const sim::GeneratedRegionEntry entry{source, 7, 10, true, 1, 0, 0, {}};
            const auto imported = world.install_generated_region(region, {}, std::span{&entry, 1U});
            const auto point = std::ranges::find(imported, 10U, &sim::Simulation::GeneratedSystemRef::source_id);
            const auto target = world.route_graph().find_node_by_beacon(point->beacon_id)->id;
            const auto origin = world.route_graph().find_node_by_beacon(source)->id;
            const auto& graph = world.route_graph();
            const auto match = [&](auto ids, std::uint32_t to) {
                for (auto k : ids) {
                    const auto* edge = graph.find_edge(k);
                    if (edge->to_node_id == to) return edge->departure_gate_id;
                }
                return 0U;
            };
            const auto gate = match(graph.outgoing_edges(origin), target);
            expect(gate && match(graph.outgoing_edges(target), origin) && gate != match(graph.outgoing_edges(target), origin) &&
                point->beacon_id != autonomous.front().beacon_id && world.session_generation() == generation,
                "same source ID binds independent installations and uses two gate IDs");
        }
        auto underway = scenarios::make_lr5_simulation(42);
        scenarios::reset_lr5_at_beacon(underway, 42, source);
        const auto started = underway.install_generated_region(region, {}, std::span{&one_way, 1U});
        const auto ref = std::ranges::find(started, 10U, &sim::Simulation::GeneratedSystemRef::source_id);
        expect(ref != started.end(), "A29 stable profile endpoint");
        const auto route = underway.preview_warp_routes_to_beacon(ref->beacon_id);
        expect(route.success && underway.start_warp_route(route.routes.front()).success, "A29 enter real warp state");
        const auto graph_revision = underway.route_graph().revision();
        const auto entity_count = underway.universe().galaxies.size();
        bool in_flight_rejected = false;
        try {
            underway.install_generated_region(region);
        } catch (const std::logic_error&) {
            in_flight_rejected = true;
        }
        expect(in_flight_rejected && underway.route_graph().revision() == graph_revision &&
            underway.universe().galaxies.size() == entity_count && underway.active_spacecraft().warp_drive.active(),
            "A29 active warp blocks an import without touching the ongoing segment");
    });
}
