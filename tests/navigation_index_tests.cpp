#include "support/test_world.hpp"
#include "sim/simulation.hpp"
#include "worldgen/world.hpp"

#include "graph_test_support.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

using graph_tests::expect;

void graph_positions() {
    sim::NavigationNetwork graph;
    for (std::uint32_t i = 0; i < 2048; ++i) graph.add_node({10007 + i * 19, 40003 + i * 29});
    const auto& nodes = graph.nodes();
    for (const auto& node : nodes) {
        expect(graph.find_node(node.id) == &node && graph.find_node_by_beacon(node.beacon_id) == &node,
            "graph indexes agree with storage after growth");
    }
    const auto revision = graph.revision();
    for (const auto duplicate : {sim::RouteNode{10007, 0}, sim::RouteNode{0, 40003}}) {
        bool rejected = false;
        try {
            graph.add_node(duplicate);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        expect(rejected && graph.revision() == revision && graph.nodes().size() == 2048 &&
            !graph.find_node(0) && !graph.find_node_by_beacon(0), "duplicate does not publish partially");
    }
    sim::RouteEdge edge;
    edge.from_node_id = nodes.front().id;
    edge.to_node_id = nodes.back().id;
    graph.add_edge(edge);
    graph.add_edge(edge);
    auto outgoing = graph.outgoing_edges(edge.from_node_id);
    expect(outgoing.size() == 2 && outgoing[0] == graph.edges()[0].id &&
        outgoing[1] == graph.edges()[1].id && graph.outgoing_edges(edge.to_node_id).empty(),
        "outgoing EdgeIds keep insertion order and direction");
    const auto topology = graph.topology_revision();
    expect(graph.set_edge_snapshot(outgoing.front(), false, true, 0) &&
        graph.topology_revision() == topology, "access and availability leave topology version unchanged");
    const auto edge_revision = graph.revision();
    edge.to_node_id = 0;
    bool rejected = false;
    try {
        graph.add_edge(edge);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    expect(rejected && graph.revision() == edge_revision && graph.edges().size() == 2 &&
        graph.outgoing_edges(edge.from_node_id).size() == 2, "unknown endpoint cannot publish adjacency");
    auto copy = graph;
    copy.add_node({5, 6});
    graph.clear();
    expect(graph.topology_revision() == topology + 1, "clear increments topology version");
    expect(!graph.find_node(10007) && !graph.find_node_by_beacon(40003) &&
        graph.outgoing_edges(10007).empty(), "clear releases both keys and adjacency");
    expect(copy.find_node(10007) && copy.find_node_by_beacon(6), "copied indexes are independent");
    graph.add_node({10007, 9});
    expect(graph.find_node_by_beacon(9) && !graph.find_node_by_beacon(40003), "reuse ID after clear");
}

void check_world(const sim::Simulation& simulation) {
    for (const auto& galaxy : simulation.universe().galaxies) {
        for (const auto& system : galaxy.star_systems) {
            expect(simulation.find_star_system(system.id) == &system &&
                simulation.map_galaxy_for_system(system.id) == &galaxy, "indexed system owner matches scan");
            for (const auto& beacon : system.navigation_beacons) {
                expect(simulation.find_beacon(beacon.id) == &beacon &&
                    simulation.find_star_system_for_beacon(beacon.id) == &system &&
                    simulation.map_galaxy_for_beacon(beacon.id) == &galaxy, "indexed beacon owner matches scan");
            }
        }
    }
    for (const auto& node : simulation.route_graph().nodes()) {
        expect(simulation.route_graph().find_node(node.id) == &node &&
            simulation.route_graph().find_node_by_beacon(node.beacon_id) == &node &&
            simulation.find_beacon(node.beacon_id), "topology and owner indexes match");
    }
    auto missing = std::numeric_limits<std::uint32_t>::max();
    expect(!simulation.find_beacon(missing) && !simulation.find_star_system(missing) &&
        !simulation.map_galaxy_for_system(missing), "absent IDs are not resolved");
}

worldgen::World make_region(std::uint32_t count) {
    worldgen::World region;
    for (std::uint32_t id = 1; id <= count; ++id) {
        const std::uint32_t second_galaxy_start = count / 2 + 1;
        region.systems.push_back({{id, {double(id), 0}}, id < second_galaxy_start ? 1U : 2U,
            "Index scene " + std::to_string(id), false});
        // Каталог содержит две галактики, но не объявляет межгалактический портал
        if (id > 1 && id != second_galaxy_start) {
            region.connections.push_back({id - 1, id, 1, true});
        }
    }
    return region;
}

void world_positions() {
    auto world = fixtures::port_simulation(871);
    check_world(world);
    const auto catalog = make_region(300);
    const auto refs = world.install_generated_region(catalog);
    expect(refs.size() == catalog.systems.size(), "catalog installed");
    const auto next = world.install_generated_region(make_region(3));
    expect(next.front().beacon_id != refs.front().beacon_id, "new catalog owns fresh IDs");
    check_world(world);
    auto copy = world;
    check_world(copy);
    expect(copy.find_beacon(refs.front().beacon_id) != world.find_beacon(refs.front().beacon_id),
        "copy does not retain source pointers");

    auto invalid = make_region(4);
    invalid.connections.back().distance_squared = -1;
    const auto revision = world.route_graph().revision();
    const auto galaxies = world.universe().galaxies.size();
    bool rejected = false;
    try {
        world.install_generated_region(invalid);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    expect(rejected && world.route_graph().revision() == revision && world.universe().galaxies.size() == galaxies,
        "failure after staging systems does not publish topology");
    check_world(world);
    const auto after_failure = world.install_generated_region(make_region(4));
    const auto no_failure = copy.install_generated_region(make_region(4));
    expect(after_failure.front().system_id == no_failure.front().system_id &&
        after_failure.front().beacon_id == no_failure.front().beacon_id, "failure does not consume IDs");
    check_world(world);
    fixtures::reset_port_world(world, 871);
    expect(!world.find_beacon(refs.front().beacon_id) && !world.find_star_system(refs.front().system_id) &&
        !world.route_graph().find_node_by_beacon(refs.front().beacon_id), "reset removes stale keys");
    check_world(world);
}

} // namespace

int main() {
    return graph_tests::run([] {
        graph_positions();
        world_positions();
    });
}
