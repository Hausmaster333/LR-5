#include "scenarios/lr5.hpp"
#include <sim/simulation.hpp>
#include <scenarios/strategy.hpp>
#include <travel/planner.hpp>

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace {
void require(bool result, const char* message) {
    if (!result) throw std::runtime_error(message);
}

void explicit_routes() {
    using namespace sim;
    NavigationNetwork graph;
    graph.add_node({1, 1});
    graph.add_node({2, 2});
    const auto add = [&](double seconds, double fuel) {
        RouteEdge edge;
        edge.from_node_id = 1;
        edge.to_node_id = 2;
        edge.estimated_time = seconds;
        edge.travel_use.fuel_kg = fuel;
        graph.add_edge(edge);
    };
    for (unsigned i = 1; i <= 33; ++i) add(i, i == 33 ? 1 : 2);
    RoutePlanner planner;
    RouteSearchDiagnostics info;
    for (const auto count : {1U, 3U, 33U}) {
        const auto routes = planner.find_routes(graph, 1, 2, RouteCostMode::Fast, count, {1, 0}, {}, {}, &info);
        require(routes.size() == 1 && routes.front().legs.front().edge == graph.edges().back().id,
                "T24: candidate limit must not hide affordable parallel edge");
        require(info.resource_edges_filtered == 32 && info.examined == 1, "T24: accounting");
    }
    graph.add_node({300, 300});
    RouteEdge unrelated{};
    unrelated.from_node_id = 300;
    unrelated.to_node_id = 1;
    graph.add_edge(unrelated);
    unsigned calls = 0;
    planner.find_routes(graph, 1, 2, RouteCostMode::Fast, 3, {2, 0}, [&](const auto& edge) {
        require(edge.from_node_id == 1, "unreachable policy");
        ++calls;
        return true;
    }, {}, &info);
    require(calls == 33, "one evaluation per visited edge");
    const auto partial = planner.find_routes(graph, 1, 2, RouteCostMode::Fast, 3, {2, 0}, {}, {2}, &info);
    require(!partial.empty() && info.status == search::SearchStatus::BudgetExceeded &&
            info.coverage == RouteCoverage::BudgetLimit && info.expanded == 2, "T26: keep found route and cutoff");
    planner.find_routes(graph, 1, 2, RouteCostMode::Fast, 1, {0, 0}, {}, {}, &info);
    require(info.refusal == RouteRefusal::ResourceLimited && info.status != search::SearchStatus::NoPath,
        "T26: screened graph is not proof of disconnection");
    planner.find_routes(graph, 0, 2, RouteCostMode::Fast, 1, {}, {}, {}, &info);
    require(info.status == search::SearchStatus::InvalidQuery && !info.outcome, "T23: invalid query");
    planner.find_routes(graph, 1, 2, RouteCostMode::Fast, 1, {2, 0}, {}, {0}, &info);
    require(info.status == search::SearchStatus::BudgetExceeded && info.expanded == 0, "T23: zero budget");
    for (const double seconds : {-1.0, std::numeric_limits<double>::max()}) {
        graph.clear();
        graph.add_node({1, 1});
        graph.add_node({2, 2});
        add(seconds, 0);
        planner.find_routes(graph, 1, 2, RouteCostMode::Fast, 1, {}, {}, {}, &info);
        require(info.status == (seconds < 0 ? search::SearchStatus::InvalidCost : search::SearchStatus::CostLimitReached),
            "T23: invalid cost distinguished from duration overflow");
    }
}

void sum_and_invalidation() {
    using namespace sim;
    auto world = scenarios::make_lr5_simulation(871);
    AgentSimulation controller(world);
    const auto fixture = create_strategy_scenario(world, controller);
    const auto& graph = world.route_graph();
    const auto* source = graph.find_node_by_beacon(fixture.source);
    require(source != nullptr, "strategy fixture source");
    std::vector<graph::EdgeId> outgoing;
    for (const auto& edge : graph.edges())
        if (edge.from_node_id == source->id) outgoing.push_back(edge.id);
    require(!outgoing.empty(), "strategy fixture exits");
    for (const auto id : outgoing)
        world.set_edge_policy(id, {factions::AccessPolicy::Closed, {}});
    HierarchicalNavigation hierarchy;
    HierarchyResult proof;
    const auto blocked = world.preview_hierarchical_for_ship(fixture.ship, fixture.source, fixture.target, hierarchy, &proof);
    require(!blocked.success && blocked.search.status == search::SearchStatus::NoPath &&
            proof.status == HierarchyStatus::NoPath, "T22: hierarchy proves inaccessible");
    auto known = graph;
    for (auto id : outgoing) known.set_edge_snapshot(id, false, false, 0);
    const auto no_path = world.preview_known_routes_for_ship(fixture.ship, fixture.source, fixture.target, known,
        {1000, 1e12});
    require(no_path.search.status == search::SearchStatus::NoPath, "T22: known graph proves inaccessible");
    for (const auto id : outgoing)
        world.set_edge_policy(id, {factions::AccessPolicy::PublicAccess, {}});
    const auto reopened = world.preview_hierarchical_for_ship(fixture.ship, fixture.source, fixture.target, hierarchy, &proof);
    require(reopened.success && !proof.snapshot_reused, "T22: reopened route invalidates hierarchy");
    const auto& solar = world.active_star_system().navigation_beacons;
    const auto find_solar = [&](const char* name) {
        const auto found = std::find_if(solar.begin(), solar.end(), [name](const auto& beacon) {
            return beacon.name == name;
        });
        require(found != solar.end(), "solar fixture beacon");
        return found->id;
    };
    const auto refused = world.preview_hierarchical_for_ship(fixture.ship, find_solar("Earth: beacon 1"),
        find_solar("Saturn: beacon 1"), hierarchy,
        &proof, travel::Resources{0, 0});
    require(!refused.success && refused.search.hierarchy_refusal == RouteRefusal::HierarchyUnpayable &&
            refused.search.expanded >= proof.abstract_expanded, "T27: reserve fallback preserves both causes/work");

    const auto nodes = graph.nodes();
    const auto middle = std::find_if(nodes.begin(), nodes.end(), [&](const auto& node) {
        return node.beacon_id != fixture.source && node.beacon_id != fixture.target;
    });
    require(middle != nodes.end(), "known hybrid fixture midpoint");
    NavigationNetwork hybrid;
    hybrid.add_node({1, fixture.source});
    hybrid.add_node({2, (*middle).beacon_id});
    hybrid.add_node({3, fixture.target});
    const auto add = [&](std::uint32_t from, std::uint32_t to, double seconds, double energy) {
        RouteEdge edge;
        edge.from_node_id = from;
        edge.to_node_id = to;
        edge.estimated_time = seconds;
        edge.travel_use.energy_j = energy;
        hybrid.add_edge(edge);
    };
    add(1, 2, 1, 6);
    add(2, 3, 1, 6);
    add(1, 3, 3, 8);
    const auto hybrid_result = world.preview_known_hybrid_for_ship(fixture.ship, fixture.source, fixture.target,
        hybrid, {0, 10}, {}, {});
    require(!hybrid_result.success && hybrid_result.search.status == search::SearchStatus::Found &&
        hybrid_result.search.refusal == RouteRefusal::ResourceLimited && hybrid_result.search.resource_rejected == 1,
        "T25: checked fastest mixed route can exceed reserve without implying graph disconnection");

    RouteSearchDiagnostics info;
    const auto sample = RoutePlanner{}.find_routes(hybrid, 1, 3, RouteCostMode::EarliestArrival,
        1, {0, 10}, {}, {}, &info);
    require(sample.empty() && info.coverage == RouteCoverage::SampleLimit &&
            info.refusal == RouteRefusal::ResourceLimited && info.resource_rejected == 1 &&
            info.status != search::SearchStatus::NoPath, "T26: k rejected totals are not disconnection");
    const auto wider = RoutePlanner{}.find_routes(hybrid, 1, 3, RouteCostMode::EarliestArrival, 2, {0, 10});
    require(wider.size() == 1 && wider.front().legs.size() == 1, "T26: later sample can be feasible");

    hybrid.clear();
    hybrid.add_node({1, fixture.source});
    hybrid.add_node({2, (*middle).beacon_id});
    hybrid.add_node({3, fixture.target});
    add(1, 2, 1e17, 0);
    add(2, 3, 1e17, 0);
    const auto overflow = world.preview_known_hybrid_for_ship(fixture.ship, fixture.source, fixture.target,
        hybrid, {0, 0}, {}, {});
    require(!overflow.success && overflow.search.status == search::SearchStatus::CostLimitReached,
        "T23: duration sum overflow remains a cost bound in mixed routing");

    travel::Resources stock{2.0, 0.0};
    require(travel::debit(stock, travel::conservative_debit({1.01, 0.0})) && stock.fuel_kg == 0 &&
            !travel::debit(stock, travel::conservative_debit({0.01, 0.0})), "T27: ceil each leg only for reserve");
}
}

int main() {
    explicit_routes();
    sum_and_invalidation();
}
