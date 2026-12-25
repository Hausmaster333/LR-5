#include "scenarios/generated_session.hpp"
#include "graph_test_support.hpp"
#include <sim/navigation/warp_disturbance.hpp>
#include "world_geometry_fixture.hpp"
#include "scenarios/frontier_models.hpp"
#include "sim/navigation/hierarchical_navigation.hpp"

#include <algorithm>
#include <iostream>
#include <set>

namespace {

using graph_tests::expect;

void local_transfer() {
    sim::UniversePlan plan;
    plan.galaxies = {{9, "Local", {}, {}, 0, 1}};
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.fleet = 1;
    sim::Frontier scene(plan, settings);
    const auto& base = scene.outposts().front();
    auto& agents = scene.civilians();
    const auto ship = base.ships.front();
    const auto source = base.depot + 1;
    expect(agents.add_depot({source, base.beacon, base.station}, 5, 10, 0), "independent second depot");
    const auto id = agents.submit_delivery(ship, source, base.depot, 3);
    for (unsigned i = 0; i < 240; ++i) scene.step();
    expect(agents.activity(ship) && agents.activity(ship)->source == sim::WorkSource::Order &&
        agents.delivery_order(id)->status == sim::DeliveryStatus::Reserved &&
        agents.depots().at(source).stock == 5, "beacon does not load cargo");
    for (unsigned i = 0; i < 60 * travel::ticks_per_second && !agents.depots().at(base.depot).stock; ++i)
        scene.step();
    expect(agents.delivery_order(id)->status == sim::DeliveryStatus::Delivered &&
        agents.depots().at(source).stock == 2 && agents.depots().at(base.depot).stock == 3,
        "distinct ledgers on one anchor, no fictional warp");
}

void terminal_contact() {
    sim::UniversePlan plan;
    plan.galaxies = {{9, "Contact", {}, {}, 0, 1}};
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.fleet = 1;
    sim::Frontier scene(plan, settings);
    const auto& port = scene.outposts().front();
    auto& agents = scene.civilians();
    const auto source = port.depot + 1;
    const auto ship = port.ships.front();
    auto* actor = sim::WorldGeometryFixture::find_ship_for_setup(scene.world(), ship);
    const auto* host = scene.world().find_station(port.station);
    expect(agents.add_depot({source, port.beacon, port.station}, 5, 10, 0), "physical pickup depot");
    const auto order = agents.submit_delivery(ship, source, port.depot, 3);
    const auto hold = [&](double distance, double speed, unsigned ticks) {
        for (unsigned i = 0; i < ticks; ++i) {
            actor->previous_position = actor->body.position = host->structural_origin() + sim::Vec2{0, distance};
            actor->body.velocity = host->body.velocity + sim::Vec2{speed, 0};
            scene.step();
        }
        expect(agents.depots().at(source).stock == 5 && !actor->cargo_lots, "no transfer without continuous contact");
    };
    hold(1451., 0, 120);
    hold(1300., 5.1, 120);
    hold(1300., 0, 40);
    hold(1451., 0, 1);
    hold(1300., 0, 40);
    sim::WorldGeometryFixture::remove_terminal(scene.world(), ship);
    for (unsigned i = 0; i < 120; ++i) scene.step();
    expect(agents.delivery_order(order)->status == sim::DeliveryStatus::Reserved && !actor->cargo_lots,
        "loss of one terminal prevents remote service");
    for (unsigned i = 0; i < 12000 && !actor->docked(); ++i) scene.step();
    expect(actor->docked() && actor->docking->station_id == port.station, "missing terminal requires a latch");
    agents.cancel_delivery(order);
    scene.step();
    expect(!actor->docked() && agents.delivery_order(order)->status == sim::DeliveryStatus::Cancelled &&
           agents.depots().at(source).stock == 5 && !agents.depots().at(port.depot).reserved_in,
           "cancel before loading releases dock and both reserves");
}

void occupied_port() {
    sim::UniversePlan plan;
    plan.galaxies = {{9, "Occupied", {}, {}, 0, 1}};
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.dock_only_interval = 1;
    settings.fleet = 2;
    sim::Frontier scene(plan, settings);
    const auto& port = scene.outposts().front();
    auto& world = scene.world();
    auto& host = sim::WorldGeometryFixture::station_for_setup(world, port.station);
    const auto center = host.ports.at(2);
    host.ports = {center};
    auto* blocker = sim::WorldGeometryFixture::find_ship_for_setup(world, port.ships.back());
    auto* hauler = sim::WorldGeometryFixture::find_ship_for_setup(world, port.ships.front());
    blocker->body.angle = blocker->previous_angle = sim::constants::pi / 2;
    blocker->body.position = blocker->previous_position = host.world_point(center.local_position) + sim::Vec2{0, 15};
    blocker->body.velocity = host.body.velocity;
    expect(world.try_toggle_docking_for_ship(blocker->id, port.station, true).success && blocker->docked(),
        "occupy the last port");
    hauler->body.position = hauler->previous_position = host.structural_origin() + sim::Vec2{0, 1400};
    hauler->body.velocity = host.body.velocity;
    auto& agents = scene.civilians();
    const auto source = port.depot + 1;
    expect(agents.add_depot({source, port.beacon, port.station}, 5, 10, 0), "dock-only pickup depot");
    const auto order = agents.submit_delivery(hauler->id, source, port.depot, 3);
    for (unsigned i = 0; i < travel::ticks_per_second; ++i) scene.step();
    const auto state = agents.activity(hauler->id);
    expect(state && state->cargo_phase == sim::CargoPhase::WaitingForPort &&
        agents.depots().at(source).stock == 5 && !hauler->cargo_lots, "no service through an occupied port");
    expect(world.try_toggle_docking_for_ship(blocker->id).success, "release the berth");
    blocker->body.position = blocker->previous_position = host.structural_origin() + sim::Vec2{3000, 0};
    const auto& receipt = *agents.delivery_order(order);
    for (unsigned i = 0; i < 100 * travel::ticks_per_second && receipt.status != sim::DeliveryStatus::Delivered; ++i)
        scene.step();
    expect(receipt.status == sim::DeliveryStatus::Delivered && receipt.loaded_at_dock &&
        receipt.delivered_at_dock && !hauler->docked() && agents.depots().at(port.depot).stock == 3,
        "reuse and release a free port");
}

void station_initiative() {
    sim::UniversePlan plan;
    plan.galaxies = {{1, "Local", {}, {}, 0, 4}};
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.start = sim::FleetStart::Autonomous;
    settings.settlements = 4;
    settings.fleet = 4;
    settings.reach_ly = 1000;
    sim::Frontier scene(plan, settings);
    std::vector<std::uint32_t> consumers;
    for (const auto& port : scene.outposts()) {
        if (!port.exporter) consumers.push_back(port.station);
    }
    expect(consumers.size() == 3, "three recipients");
    expect(scene.set_station_control(consumers[0], sim::StationControl::Passive) &&
        scene.set_station_control(consumers[1], sim::StationControl::Automatic), "mix station control modes");
    scene.step();
    const auto* passive = scene.station_controller(consumers[0]);
    const auto* automatic = scene.station_controller(consumers[1]);
    const auto* agent = scene.station_controller(consumers[2]);
    expect(!passive->decision.active() && automatic->decision.requested == settings.demand &&
        agent->mode == sim::StationControl::Agent && agent->decision.requested == settings.demand,
        "local supply requests");
    for (unsigned i = 0; i < 360; ++i) scene.step();
    const auto& stock = scene.civilians().depots();
    expect(stock.at(passive->depot).reserved_in == 0 && !agent->decision.requested &&
        !automatic->decision.requested && stock.at(agent->depot).reserved_in == settings.demand,
        "committed supplies cover demand, passive depot does not request");
    expect(!agent->history.empty() && agent->history.front().requested == settings.demand,
        "agent records its own decisions");
}

void local_industry() {
    sim::UniversePlan plan;
    plan.galaxies = {{9, "Local", {}, {}, 0, 1}};
    plan.belt_probability = 1;
    plan.ring_probability = 0;
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.local_ports = 1;
    settings.fleet = 4;
    settings.start = sim::FleetStart::Autonomous;
    settings.demand = 24;
    settings.replenishment_seconds = 500;
    sim::Frontier scene(plan, settings);
    const auto& hub = scene.outposts().front();
    const auto& mine = scene.outposts().back();
    const auto& stores = scene.civilians().depots();
    expect(mine.site && mine.exporter && mine.beacon != hub.beacon && hub.system == mine.system,
           "independent mine and hub in one system");
    const auto ship = mine.ships.front();
    expect(scene.survey(hub.ships.front()).empty(), "hub cannot scan a remote belt");
    expect(scene.survey(ship).size() == 1, "mine sensors see only the local deposit");
    const auto before = *scene.observation(ship, *mine.site);
    expect(!scene.extract(ship, *mine.site, 1), "no instant extraction into a port");
    scene.step();
    expect(!scene.stats().mobile_mined && !stores.at(hub.depot).stock, "mobile drill requires time");
    bool loaded = false;
    bool transit = false;
    bool delivered = false;
    for (unsigned i = 0; i < 180 * travel::ticks_per_second; ++i) {
        scene.step();
        const auto* actor = scene.world().find_spacecraft(ship);
        loaded |= actor->cargo_lots > 0;
        transit |= loaded && actor->warp_drive.active();
        const auto& target = stores.at(hub.depot);
        if (target.stock && transit && actor->cargo_lots == 0) {
            expect(target.stock == target.minerals.ore + target.minerals.ice &&
                (before.mineral == sim::Mineral::Ore ? !target.minerals.ice : !target.minerals.ore),
                "mineral type survives delivery");
            delivered = true;
            break;
        }
    }
    const auto& stats = scene.stats();
    expect(delivered && stats.mobile_mined && stats.mined > stats.mobile_mined, "two forms of physical extraction");
    expect(stats.mined == stats.in_cargo + stores.at(hub.depot).stock + stores.at(mine.depot).stock,
        "station and miners share finite stock");
    expect(scene.observation(ship, *mine.site)->remaining == before.remaining, "private report ages independently");
    const auto witness = hub.ships.front();
    auto* observer = sim::WorldGeometryFixture::find_ship_for_setup(scene.world(), witness);
    observer->body.position = scene.world().find_station(mine.station)->structural_origin() + sim::Vec2{0, 2000};
    expect(scene.survey(witness).size() == 1 &&
        scene.observation(witness, *mine.site)->remaining + stats.mined == before.remaining,
        "new survey accounts for both miners and station production");
}

void survey_chain() {
    sim::UniversePlan plan;
    plan.galaxies = {{1, "Chain", sim::Vec2{}, {}, 0, 0}};
    plan.authored = {{{0, {0, 0}}, 1, "Base", false}, {{1, {50, 0}}, 1, "Near", false},
                     {{2, {100, 0}}, 1, "Far", false}, {{3, {170, 0}}, 1, "Outside", false}};
    plan.belt_probability = 1;
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.local_ports = 1;
    settings.fleet = 6;
    settings.start = sim::FleetStart::Autonomous;
    settings.warp_disturbances = true;
    sim::Frontier scene(plan, settings);
    const auto home = scene.origins().at(0).system_id;
    const auto far = scene.origins().at(2).system_id;
    const auto isolated = scene.origins().at(3).system_id;
    std::uint32_t scout = 0;
    for (unsigned i = 0; i < 220 * travel::ticks_per_second; ++i) {
        scene.step();
        for (const auto& vessel : scene.world().spacecrafts()) {
            if (!vessel.physically_present()) continue;
            expect(vessel.current_system_id != isolated, "no jump beyond the drive range");
            if (vessel.current_system_id == far) scout = vessel.id;
            if (scout && vessel.id == scout && vessel.current_system_id == home) {
                expect(scene.stats().explored_systems == 2, "each reachable system counted once");
                return;
            }
        }
    }
    expect(false, "two-hop survey must return to the original port");
}

void delayed_jump() {
    sim::UniversePlan plan;
    plan.galaxies = {{1, "Disturbance", {}, {}, 0, 1}};
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.warp_disturbances = true;
    settings.fleet = 3;
    plan.seed = 4;
    sim::Frontier scene(plan, settings);
    auto& world = scene.world();
    const auto& hub = scene.outposts().front();
    const auto* actor = world.find_spacecraft(hub.ships.front());
    const auto exit = actor->body.position + sim::Vec2{0, 1e8};
    expect(world.start_expedition(actor->id, hub.system, exit, {200, 100, 10}).success, "free warp");
    for (unsigned i = 0; i < 30 * travel::ticks_per_second && actor->physically_present(); ++i) scene.step();
    const auto& state = actor->warp_drive.execution;
    expect(state.state == sim::WarpState::Transit, "entered warp");
    expect(state.delay_ticks > 0, "encounter in the reference session");
    const auto offset = state.exit_offset;
    const auto paid = actor->warp_energy_j;
    const auto due = state.admitted_tick + state.transit_ticks;
    // За время подготовки корабль сместился. Длительность берётся на момент допуска.
    const auto nominal = travel::duration_ticks((exit - actor->body.position).length() / 1e6 / 100);
    expect(nominal && state.transit_ticks == *nominal + state.delay_ticks && offset.length() > 0,
        "disturbance is part of the deadline");
    while (world.tick() + 1 < due) scene.step();
    const auto block = [&](int slot, sim::Vec2 point) {
        auto* obstacle = sim::WorldGeometryFixture::find_ship_for_setup(world, hub.ships.at(slot));
        obstacle->body.position = obstacle->previous_position = point;
        obstacle->body.velocity = {};
    };
    block(1, exit);
    block(2, exit + offset);
    scene.step();
    expect(state.issue == sim::WarpIssue::WaitingExit && !actor->physically_present(), "both exits occupied");
    block(2, exit + sim::Vec2{10000, 0});
    scene.step();
    expect(actor->physically_present() && (actor->previous_position - exit - offset).length() < 1 &&
        actor->warp_energy_j == paid, "same deviation and single debit after retry");
    expect(!state.delay_ticks && state.exit_offset.length_squared() == 0, "encounter ends on arrival");
}

void local_jump() {
    sim::UniversePlan plan;
    plan.galaxies = {{1, "Jump", {}, {}, 0, 1}};
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.fleet = 1;
    sim::Frontier scene(plan, settings);
    const auto& hub = scene.outposts().front();
    const auto ship = hub.ships.front();
    auto& world = scene.world();
    const auto* actor = world.find_spacecraft(ship);
    const auto exit = actor->body.position + sim::Vec2{0, 1e8};
    expect(!world.start_expedition(ship, hub.system, exit, {10, 100, 1}).success,
           "coordinate outside drive range");
    const auto* host = world.find_station(hub.station);
    const auto blocked = host->world_point(host->colliders.front().local_center);
    expect(!world.start_expedition(ship, hub.system, blocked, {200, 100, 1}).success,
           "blocked coordinate rejected before departure");
    const auto energy = actor->warp_energy_j;
    expect(world.start_expedition(ship, hub.system, exit, {200, 100, 10}).success, "local free warp");
    bool absent = false;
    for (unsigned i = 0; i < 60 * travel::ticks_per_second; ++i) {
        scene.step();
        if (!actor->physically_present()) absent = true;
        else if (absent) {
            expect((actor->body.position - exit).length() < 1e5 && actor->warp_energy_j < energy,
                "free arrival with energy debit");
            return;
        }
    }
    expect(false, "local warp never arrived");
}

void corridors() {
    sim::UniversePlan plan;
    plan.galaxies = {{1, "A", sim::Vec2{}, {}, 0, 0}, {2, "B", sim::Vec2{30, 0}, {}, 10, 0}};
    plan.authored = {{{0, {0, 0}}, 1, "A0", false}, {{1, {0, 2}}, 1, "A1", false},
                     {{10, {0, 0}}, 2, "B0", false}, {{11, {0, 2}}, 2, "B1", false}};
    sim::SettlementPlan settings;
    settings.models = scenarios::frontier_models(8, false);
    settings.fleet = 4;
    settings.settlements = 2;
    settings.dock_only_interval = 3;
    settings.colonies = {{10, 2, 1, 2}};
    settings.corridor_speed_ly_s = 10;
    sim::Frontier scene(plan, settings);
    auto& world = scene.world();
    const auto& home = scene.outposts()[0];
    const auto& other = scene.outposts()[2];
    const auto ship = home.ships.front();
    sim::HierarchicalNavigation planner;
    const auto route = world.preview_hierarchical_for_ship(ship, home.beacon, other.beacon, planner);
    expect(route.success && route.routes.front().legs.size() == 1, "direct corridor");
    const auto& graph = world.route_graph();
    for (const auto& edge : graph.edges()) {
        if (edge.type == sim::RouteEdgeType::Intergalactic &&
            graph.find_node(edge.from_node_id)->beacon_id == home.beacon) {
            expect(world.set_gate_integrity(edge.departure_gate_id, 0), "disable installation");
        }
    }
    const auto fallback = world.preview_hierarchical_for_ship(ship, home.beacon, other.beacon, planner);
    expect(fallback.success && fallback.routes.front().legs.size() == 3,
        "local gates and second corridor survive failure of the first gateway");
    expect(scene.extract(ship, scene.survey(ship).at(0), 4), "initial extraction");
    const auto id = scene.request_supply(ship, other.depot);
    std::set<std::uint32_t> visited;
    const auto deadline = 180 * travel::ticks_per_second;
    while (world.tick() < deadline && scene.civilians().delivery_order(id)->status != sim::DeliveryStatus::Delivered) {
        const auto* actor = world.find_spacecraft(ship);
        if (actor->physically_present()) visited.insert(actor->current_system_id);
        scene.step();
    }
    std::cout << "reroute tick=" << world.tick() << " systems=" << visited.size()
              << " status=" << static_cast<int>(scene.civilians().delivery_order(id)->status)
              << " reason=" << scene.civilians().delivery_order(id)->reason << std::endl;
    const auto& receipt = *scene.civilians().delivery_order(id);
    expect(!receipt.loaded_at_dock && receipt.delivered_at_dock && !world.find_spacecraft(ship)->docked(),
           "remote pickup and physical docking with automatic release");
    expect(visited.size() == 4, "carrier visits both alternate gateway systems");
    expect(scene.civilians().depots().at(other.depot).stock == 4 &&
        world.find_spacecraft(ship)->current_system_id == other.system, "physical intergalactic delivery");
}

} // namespace

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        local_transfer();
        terminal_contact();
        occupied_port();
        station_initiative();
        local_industry();
        local_jump();
        delayed_jump();
        survey_chain();
        const auto free = sim::warp_disturbance({}, false, {}, .06, 0);
        const auto beacon = sim::warp_disturbance({}, true, {}, .06, 0);
        const auto rough = sim::warp_disturbance({0, 1}, true, {}, .06, 0);
        const auto gates = sim::warp_disturbance({0, 1}, true, 1., .06, 0);
        const auto damaged = sim::warp_disturbance({0, 1}, true, .3, .06, 0);
        expect(free.delay && !beacon.delay && gates.delay && gates.delay < damaged.delay &&
            damaged.delay < rough.delay && gates.offset.length() < rough.offset.length(),
            "guidance, weather and integrity affect exposure");
        corridors();
        auto scene = scenarios::generated_session(123);
        const auto& world = scene->world();
        const auto pilot = world.active_spacecraft_id_value();
        expect(pilot && !world.tick() && world.spacecrafts().size() == 1000 &&
            scene->outposts().size() > 66, "default session");
        std::size_t controllers = 0;
        for (const auto& vessel : world.spacecrafts()) {
            const auto crew = scene->civilians().activity(vessel.id);
            if (vessel.id == pilot) expect(!crew, "pilot has no civilian controller");
            else {
                expect(crew && crew->idle && !crew->goal && !crew->complete &&
                    crew->steps.empty() && crew->owner == agents::Controller::Agent, "crew before first job");
                ++controllers;
            }
        }
        expect(controllers == 999, "all civilians have controllers");
        std::set<std::uint32_t> gateways;
        for (const auto& galaxy : world.atlas()) {
            unsigned ports = 0, exporters = 0, local = 0, bridges = 0, corridors = 0;
            std::map<std::uint32_t, std::set<std::uint32_t>> installations;
            std::set<std::uint32_t> inhabited;
            for (const auto& port : scene->outposts()) {
                if (world.map_galaxy_for_system(port.system) != &galaxy) continue;
                expect(port.depot != port.beacon && !port.ships.empty(), "independent warehouse, local fleet");
                ++ports;
                inhabited.insert(port.system);
                exporters += port.exporter;
            }
            const auto& graph = world.route_graph();
            std::set<std::pair<std::uint32_t, std::uint32_t>> seen;
            for (const auto& edge : graph.edges()) {
                if (world.map_galaxy_for_beacon(graph.find_node(edge.from_node_id)->beacon_id) != &galaxy) continue;
                expect(seen.emplace(edge.from_node_id, edge.to_node_id).second, "duplicate lane");
                if (edge.type == sim::RouteEdgeType::Intergalactic) {
                    expect(edge.departure_gate_id && edge.arrival_gate_id &&
                        gateways.insert(edge.departure_gate_id).second, "distinct gate installations");
                    ++bridges;
                } else if (edge.type == sim::RouteEdgeType::Interstellar) {
                    const auto* system = world.map_system_for_beacon(graph.find_node(edge.from_node_id)->beacon_id);
                    installations[system->id].insert(edge.departure_gate_id);
                    ++local;
                } else {
                    expect(!edge.departure_gate_id && !edge.arrival_gate_id, "no gates on local corridors");
                    ++corridors;
                }
            }
            std::cout << galaxy.name << " ports=" << ports << " exporters=" << exporters
                      << " systems=" << inhabited.size() << " lanes=" << local / 2 << " local=" << corridors / 2 << " corridors=" << bridges << std::endl;
            expect(ports > inhabited.size() && exporters && exporters < ports && local > 2 * inhabited.size() &&
                bridges == 2 && corridors == 2 * (ports - inhabited.size()), "active region");
            expect(installations.size() == inhabited.size(), "connected systems");
            for (const auto& [system, gates] : installations)
                expect(!gates.contains(0) && gates.size() <= 2, "one or two interstellar installations per system");
        }
        for (int tick = 0; tick < 4200; ++tick) scene->step();
        expect(world.tick() == 4200 && pilot == world.active_spacecraft_id_value() &&
            scene->stats().active_orders, "autonomous work with persistent pilot");
        const auto& stats = scene->stats();
        auto accounted = stats.in_cargo + stats.consumed + scene->civilians().cargo_lost();
        for (const auto& [id, depot] : scene->civilians().depots()) {
            expect(depot.reserved_out <= depot.stock && depot.stock + depot.reserved_in <= depot.capacity,
                "invalid depot reservation");
            accounted += depot.stock;
        }
        expect(accounted == stats.mined && stats.mined > 0, "unbalanced session cargo");
    });
}
