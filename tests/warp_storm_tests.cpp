#include "scenarios/frontier_models.hpp"
#include "scenarios/generated_session.hpp"
#include "sim/navigation/hierarchical_navigation.hpp"
#include "graph_test_support.hpp"
#include "support/fleet_setup.hpp"

#include <algorithm>
#include <limits>
#include <vector>

namespace {

using graph_tests::expect;
using graph_tests::expect_throws;
constexpr auto second = travel::ticks_per_second;

sim::Frontier pair_session() {
    sim::UniversePlan plan;
    plan.seed = 120;
    plan.galaxies = {{1, "Region", {}, {}, 100, 8}};
    plan.authored = {{{0, {0, 0}}, 1, "Origin", false}, {{1, {3, 4}}, 1, "Near", false}};
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = 2;
    settings.fleet = 2;
    settings.reach_ly = 5;
    return sim::Frontier(plan, settings);
}

sim::WarpStorm front() {
    sim::WarpStorm storm;
    storm.galaxy = 1;
    storm.origin = {1.5, 2};
    storm.radius = 1;
    storm.predictable = false;
    storm.duration = 16 * second;
    return storm;
}

void geometry() {
    auto storm = front();
    expect(storm.exposure({}, {3,4}, 0) == 1 && storm.exposure({}, {}, 0) == 0,
        "crossing with both endpoints outside");
    expect(storm.exposure({.5,2}, {.5,4}, 0) == 0, "tangent is safe");
    storm.velocity = {1,0};
    expect(storm.exposure({}, {3,4}, 4 * second) == 0, "moving center");
    storm.predictable = true;
    storm.start = second;
    expect(!storm.intensity(0) && !storm.intensity(second) && storm.intensity(second * 6) == 1 &&
           !storm.intensity(storm.end()), "forecast, ramp, peak, expiry");
    expect(sim::storm_blocks(.9, 0) && !sim::storm_blocks(.9, 1) && sim::storm_blocks(.98, 1),
           "equipment and absolute limit");
}

void bridges() {
    auto scene = scenarios::generated_session(123);
    auto& world = scene->world();
    const auto& graph = world.route_graph();
    const auto revision = graph.revision();
    std::vector<graph::EdgeId> bridges;
    for (const auto& edge : graph.edges())
        if (edge.type == sim::RouteEdgeType::Intergalactic && edge.from_node_id < edge.to_node_id)
            bridges.push_back(edge.id);
    expect(bridges.size() == 2, "two routes");
    const auto& edge = *graph.find_edge(bridges.front());
    const auto a = graph.find_node(edge.from_node_id)->beacon_id;
    const auto b = graph.find_node(edge.to_node_id)->beacon_id;
    sim::HierarchicalNavigation hierarchy;
    const auto hops = [&](auto from, auto to) {
        const auto preview = world.preview_hierarchical_for_ship(world.active_spacecraft_id_value(),
            from, to, hierarchy);
        return preview.success ? preview.routes.front().legs.size() : 0;
    };
    expect(hops(a,b) == 1, "direct");
    auto storm = front();
    storm.corridor = edge.id;
    const auto first = world.add_storm(storm);
    expect(hops(a,b) == 3 && hops(b,a) == 3, "replan both ways");
    sim::Simulation snapshot(world);
    storm.corridor = bridges.back();
    const auto second_id = world.add_storm(storm);
    expect(!hops(a,b) && !hops(b,a), "isolation");
    expect(world.remove_storm(second_id) && hops(a,b) == 3, "one reopens");
    expect(world.remove_storm(first) && !world.remove_storm(first) && hops(a,b) == 1, "restore");
    expect(!snapshot.passage_open(edge) && world.passage_open(edge) && revision == graph.revision(),
           "snapshot weather isolated from original, no topology writes");
    const auto overlap = world.add_storm(storm);
    const auto duplicate = world.add_storm(storm);
    const auto& other = *graph.find_edge(bridges.back());
    expect(world.remove_storm(overlap) && !world.passage_open(other), "overlap");
    expect(world.set_gate_integrity(other.departure_gate_id, 0) && world.remove_storm(duplicate) &&
           !world.passage_open(other), "decay does not repair hardware");
}

void admission() {
    auto scene = pair_session();
    auto& world = scene.world();
    const auto& a = scene.outposts().front();
    const auto& b = scene.outposts().back();
    const auto id = a.ships.front();
    const auto* actor = world.find_spacecraft(id);
    const auto energy = actor->warp_energy_j;
    const auto routes = world.preview_known_routes_for_ship(id, a.beacon, b.beacon,
        world.live_navigation_for_ship(id), {actor->fuel_mass, energy});
    expect(routes.success && world.start_warp_route_for_ship(id, routes.routes.front(), false).success, "arm");
    auto storm = front();
    storm.start = 2 * second;
    world.add_storm(storm);
    for (int i = 0; i < 10 * int(second); ++i) scene.step();
    expect(actor->warp_drive.execution.issue == sim::WarpIssue::Storm && actor->warp_energy_j == energy &&
        actor->physically_present(), "closing during preparation rejects without debit");
    expect(!world.regional_weather(a.system, a.system, id).blocked &&
        world.regional_weather(a.system, b.system, id).blocked, "scale separation");
    expect(world.start_expedition(id, b.system, {}, {10, 2, 1}, b.beacon).issue == sim::WarpIssue::Storm,
        "expedition cannot cross an opaque front");
    while (world.tick() < storm.end()) scene.step();
    expect(world.storms().empty() && world.start_warp_route_for_ship(id, routes.routes.front(), false).success,
           "expired front gone");
    for (int i = 0; i < 15 * int(second) && !actor->warp_drive.transit_id(); ++i) scene.step();
    const auto& execution = actor->warp_drive.execution;
    const auto due = execution.admitted_tick + execution.transit_ticks;
    const auto paid = actor->warp_energy_j;
    expect(actor->warp_drive.transit_id() && due > world.tick(), "admitted");
    storm.start = world.tick();
    world.add_storm(storm);
    while (world.tick() < due) scene.step();
    expect(actor->physically_present_in(b.system) && actor->warp_energy_j == paid &&
        execution.entry_storm == 0, "admitted trip keeps deadline and cost");
    storm.radius = -1;
    expect_throws<std::invalid_argument>([&] { world.add_storm(storm); }, "invalid radius");
    storm.start = std::numeric_limits<travel::Tick>::max();
    expect_throws<std::invalid_argument>([&] { world.add_storm(storm); }, "overflow");
}

void automatic_weather() {
    auto first = pair_session();
    auto second_run = pair_session();
    first.world().automatic_storms(true);
    second_run.world().automatic_storms(true);
    for (int i = 0; i < 30 * int(second); ++i) {
        first.step();
        second_run.step();
    }
    const auto& a = first.world();
    const auto& b = second_run.world();
    expect(a.storms().size() == 1 && b.storms().size() == 1, "first weather event");
    const auto& x = *a.storm_by_id(a.storms().front());
    const auto& y = *b.storm_by_id(b.storms().front());
    expect(x.start == y.start && x.duration == y.duration && x.galaxy == y.galaxy &&
        x.radius == y.radius && (x.origin - y.origin).length_squared() == 0 &&
        (x.velocity - y.velocity).length_squared() == 0, "repeatable weather for same seed");
    const auto weather = a.regional_weather(first.outposts().front().system, first.outposts().back().system);
    expect(x.predictable ? weather.warning && !weather.blocked : !weather.warning && weather.strength > 0,
        "forecast precedes a predictable front only");
}

void delivery() {
    auto scene = pair_session();
    const auto order = fleet_setup::delivery(scene, 8);
    const auto id = scene.outposts().front().ships.front();
    const auto* ship = scene.world().find_spacecraft(id);
    auto& agents = scene.civilians();
    bool blocked = false, waited = false;
    for (int i = 0; i < 160 * int(second); ++i) {
        scene.step();
        if (!blocked && ship->warp_drive.execution.state == sim::WarpState::Preparing) {
            auto storm = front();
            storm.start = scene.world().tick();
            scene.world().add_storm(storm);
            blocked = true;
        }
        if (const auto actor = agents.activity(id); actor && actor->weather_wait) waited = true;
        if (agents.delivery_order(order)->status == sim::DeliveryStatus::Delivered) break;
    }
    const auto& depot = agents.depots().at(scene.outposts().back().depot);
    expect(blocked && waited, "wait on closed corridor");
    expect(agents.delivery_order(order)->status == sim::DeliveryStatus::Delivered &&
        depot.reserved_in == 0 && depot.stock == 8 && ship->cargo_lots == 0, "resume and unload once");
}

} // namespace

int main() {
    return graph_tests::run([] {
        geometry();
        bridges();
        admission();
        automatic_weather();
        delivery();
    });
}
