#include "scenarios/lr5.hpp"
#include <sim/simulation.hpp>
#include <sim/agents/agent_simulation.hpp>
#include <sim/navigation/hierarchical_navigation.hpp>
#include <worldgen/world.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>

namespace sim {

// Доступ к той же карте, которую строит планировщик ИИ.
struct AgentRouteTestAccess {
    static double measure_chart(Simulation& world, AgentSimulation& controller,
        std::uint32_t actor, std::uint32_t from, std::uint32_t to, bool local) {
        auto mission = controller.missions.at(actor);
        mission.assignment.task.local_charts = local;
        auto& policies = mission.knowledge.known_edge_policy;
        policies.clear();
        auto agent = *controller.runtime.agents().find(actor);
        const auto start = world.route_graph().find_node_by_beacon(from)->id;
        for (const auto& edge : world.route_graph().edges()) {
            if (local && edge.from_node_id != start) continue;
            agent.navigation.publish_edge(edge.id);
            policies.emplace(edge.id.value, std::pair{true, edge.risk});
        }
        const agents::AgentRead reader = agent;
        const auto before = std::chrono::steady_clock::now();
        for (unsigned i = 0; i < 10; ++i) {
            const auto view = controller.knowledge_graph(reader, true);
            const auto route = world.preview_known_routes_for_ship(actor, from, to, view,
                {24000, 1e9}, RouteCostMode::Fast, {}, 1);
            if (!route.success || route.routes.front().legs.size() != 1 ||
                route.routes.front().legs.front().quote.metrics.duration != travel::ticks_per_second)
                throw std::runtime_error("agent chart route changed");
        }
        return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - before).count() / 10;
    }
};

} // namespace sim

namespace {

using Clock = std::chrono::steady_clock;

double elapsed_us(Clock::time_point start) {
    return std::chrono::duration<double, std::micro>(Clock::now() - start).count();
}

worldgen::World make_chain(std::uint32_t count) {
    worldgen::World result;
    result.seed = 871;
    for (std::uint32_t id = 1; id <= count; ++id) {
        result.systems.push_back({{id, {double(id), 0}}, 1, "Benchmark " + std::to_string(id), false});
        if (id > 1) result.connections.push_back({id - 1, id, 1, true});
    }
    // Запасное ребро при отзыве допуска или закрытии короткого ребра.
    result.connections.push_back({1, 2, 40000, true});
    return result;
}

struct Probe {
    double us;
    travel::Tick duration;
    std::size_t edges;
    std::size_t expanded;
    bool reused;
};

Probe preview(const sim::Simulation& world, sim::HierarchicalNavigation& algorithm,
    std::uint32_t ship, std::uint32_t from, std::uint32_t to,
    travel::Resources* reserve = nullptr) {
    sim::HierarchyResult diagnostics;
    const auto started = Clock::now();
    const auto plan = world.preview_hierarchical_for_ship(ship, from, to, algorithm, &diagnostics,
        reserve ? std::optional{*reserve} : std::nullopt);
    const auto spent = elapsed_us(started);
    if (!plan.success || plan.routes.empty()) throw std::runtime_error("benchmark route not found");
    const auto& route = plan.routes.front();
    if (route.legs.empty() || route.beacon_ids.front() != from || route.beacon_ids.back() != to) {
        throw std::runtime_error("route endpoints");
    }
    auto node = world.route_graph().find_node_by_beacon(from)->id;
    travel::Tick duration = 0;
    for (const auto& leg : route.legs) {
        const auto* edge = world.route_graph().find_edge(leg.edge);
        if (!edge || edge->from_node_id != node || !edge->available ||
            !world.edge_access_for_ship(ship, *edge)) throw std::runtime_error("invalid route EdgeId");
        node = edge->to_node_id;
        duration += leg.quote.metrics.duration;
        if (reserve) {
            reserve->fuel_kg -= std::ceil(leg.quote.metrics.use.fuel_kg);
            reserve->energy_j -= std::ceil(leg.quote.metrics.use.energy_j);
            if (!travel::can_pay(*reserve, {})) throw std::runtime_error("route exceeded reserve");
        }
    }
    if (node != world.route_graph().find_node_by_beacon(to)->id) throw std::runtime_error("route direction");
    return {spent, duration, route.legs.size(), diagnostics.abstract_expanded + diagnostics.local_expanded,
        diagnostics.snapshot_reused};
}

void measure(std::uint32_t count, unsigned repeat) {
    auto world = scenarios::make_lr5_simulation(871);
    const auto systems = world.install_generated_region(make_chain(count));
    const auto first = systems.front().beacon_id;
    const auto second = systems[1].beacon_id;
    const auto middle = systems[count / 2].beacon_id;
    const auto last = systems.back().beacon_id;
    const auto ship = world.active_spacecraft_id_value();
    const auto other = world.spacecrafts().at(1).id;
    world.set_ship_faction(ship, 1);
    world.set_ship_faction(other, 2);
    const auto* source = world.route_graph().find_node_by_beacon(first);
    const auto* target = world.route_graph().find_node_by_beacon(second);
    graph::EdgeId protected_edge{};
    bool matched = false;
    for (const auto& edge : world.route_graph().edges()) {
        if (edge.from_node_id != source->id || edge.to_node_id != target->id || edge.estimated_time != 1) continue;
        protected_edge = edge.id;
        matched = true;
        break;
    }
    if (!matched) throw std::runtime_error("benchmark protected edge");
    world.set_edge_policy(protected_edge, {factions::AccessPolicy::OwnerOnly, 1});

    const auto sample = [&](const char* profile, const Probe& probe, std::size_t lookups = 0) {
        std::cout << count << ',' << repeat << ',' << profile << ',' << probe.us << ','
                  << probe.duration << ',' << probe.edges << ',' << probe.expanded << ','
                  << probe.reused << ',' << lookups << '\n';
    };

    // Считаем не умозрительные сравнения, а точки входа на один проход по графу.
    const auto lookup_start = Clock::now();
    std::uint64_t checksum = 0;
    for (const auto& edge : world.route_graph().edges()) {
        const auto* node = world.route_graph().find_node(edge.to_node_id);
        const auto* by_beacon = world.route_graph().find_node_by_beacon(node->beacon_id);
        const auto* system = world.find_star_system_for_beacon(by_beacon->beacon_id);
        checksum += system->id;
    }
    const auto lookup_us = elapsed_us(lookup_start);
    sample("lookup_pass", {lookup_us, checksum, world.route_graph().edges().size(), 0, false},
        world.route_graph().edges().size() * 3);
    const travel::Resources budget{1e15, 1e15};
    const auto prepare = Clock::now();
    const auto chart = world.live_navigation_for_ship(ship);
    const auto prepared = Clock::now();
    const auto direct = world.preview_known_routes_for_ship(ship, first, second, chart, budget,
        sim::RouteCostMode::Balanced, {}, 1);
    const auto search_us = elapsed_us(prepared);
    if (!direct.success) throw std::runtime_error("short route");
    sample("prepare", {std::chrono::duration<double, std::micro>(prepared - prepare).count(), 0, 0, 0, false});
    sample("direct", {search_us, direct.routes.front().legs.front().edge.value, 1, 0, false});
    const auto hybrid_start = Clock::now();
    const auto hybrid = world.preview_known_hybrid_for_ship(ship, first, second, chart, budget,
        {{}, {1.1, 0.1, 1}}, {});
    if (!hybrid.success) throw std::runtime_error("hybrid route");
    sample("hybrid", {elapsed_us(hybrid_start), hybrid.routes.front().legs.front().edge.value, 1, 0, false});
    sim::HierarchicalNavigation hierarchy;
    const auto cold = preview(world, hierarchy, ship, first, last);
    const auto warm = preview(world, hierarchy, ship, first, last);
    sample("full_cold", cold);
    sample("full_warm", warm);
    if (cold.duration != warm.duration || cold.edges != warm.edges) {
        throw std::runtime_error("repeat route differs");
    }
    sample("short_same_context", preview(world, hierarchy, ship, first, second));
    const auto switching = preview(world, hierarchy, other, first, last);
    sample("switch_faction", switching);
    if (switching.duration <= cold.duration) throw std::runtime_error("benchmark did not exercise permission");
    sample("one_leg", preview(world, hierarchy, ship, middle, last));

    const auto& vessel = world.active_spacecraft();
    travel::Resources remaining{vessel.fuel_mass, vessel.warp_energy_j};
    const auto out = preview(world, hierarchy, ship, first, middle, &remaining);
    const auto back = preview(world, hierarchy, ship, middle, last, &remaining);
    sample("two_legs", {out.us + back.us, out.duration + back.duration, out.edges + back.edges,
        out.expanded + back.expanded, out.reused && back.reused});
    if (out.duration + back.duration != cold.duration) throw std::runtime_error("two-leg checksum");

    if (!world.set_warp_edge_status(protected_edge, false, false)) throw std::runtime_error("close gate");
    const auto revised = preview(world, hierarchy, ship, first, last);
    sample("revised", revised);
    if (revised.duration != switching.duration) throw std::runtime_error("revision bypass differs");

    // Устаревшие сведения о закрытой линии допустимы до следующего наблюдения.
    const auto actor = world.spawn_model(scenarios::circular_placement(world,
        scenarios::civilian_design(world, scenarios::CivilianModelRole::Coaster), systems.front().system_id, 2.5e9, 0));
    sim::AgentSimulation controller(world);
    if (!controller.assign(actor, {1, agents::Role::Scout, 0, {second}}, first))
        throw std::runtime_error("scout assignment");
    for (bool local : {false, true}) {
        const auto us = sim::AgentRouteTestAccess::measure_chart(world, controller, actor, first, second, local);
        sample(local ? "agent_local" : "agent_full", {us, travel::ticks_per_second, 1, 0, false});
    }
}

} // namespace

int main() {
    std::cout << "systems,repeat,profile,us,duration_or_checksum,route_edges,expanded,snapshot_reused,lookup_calls\n";
    for (const auto count : {100U, 300U, 1000U, 2000U}) {
        for (unsigned repeat = 0; repeat <= 5; ++repeat) measure(count, repeat);
    }
}
