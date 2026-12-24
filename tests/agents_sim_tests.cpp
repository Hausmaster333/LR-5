#include "world_geometry_fixture.hpp"
#include "scenarios/lr5.hpp"
#include <sim/agents/agent_simulation.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <sstream>
#include <worldgen/world.hpp>

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

}

void cargo() {
    auto world = scenarios::make_lr5_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    if (world.active_spacecraft().docked()) world.try_toggle_docking();
    const auto& beacons = world.active_star_system().navigation_beacons;
    const auto earth = std::ranges::find(beacons, "Earth: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    const auto saturn = std::ranges::find(beacons, "Saturn: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    require(earth != beacons.end() && saturn != beacons.end(), "missing scenario beacons");
    auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    const auto ship_id = ship.id;
    ship.body.position = ship.previous_position = earth->body.position;
    ship.body.velocity = earth->body.velocity;
    sim::AgentSimulation agents(world);
    require(agents.assign(ship_id, {1, agents::Role::Cargo, earth->id, {saturn->id}}, earth->id),
            "assignment refused");
    bool took_control = false;
    bool returned = false;
    const auto original = agents.inspect(ship_id)->permit;
    for (travel::Tick tick = 0; tick < 36000 && !agents.complete(ship_id); ++tick) {
        if (ship.warp_drive.execution.state == sim::WarpState::Transit && !took_control) {
            require(agents.request_control(ship_id, agents::Controller::Player), "request player control");
            require(world.set_warp_edge_status(ship.warp_drive.execution.route.legs.front().edge, false, false),
                "close already admitted segment");
            took_control = true;
        } else if (took_control && !returned && !ship.warp_drive.active()) {
            require(agents.request_control(ship_id, agents::Controller::Agent), "request agent control");
            returned = true;
        }
        agents.tick(tick);
        if (took_control && !returned) {
            require(agents.inspect(ship_id)->permit.owner == agents::Controller::Player,
                "player did not get ownership at tick boundary");
        }
        world.step(sim::constants::fixed_time_step, {});
    }
    require(agents.complete(ship_id) && took_control && returned, "cargo did not arrive via the simulator");
    require(agents.inspect(ship_id)->permit != original, "stale controller epoch should be invalid");
    require(world.find_spacecraft(ship_id)->warp_energy_j < 1.0e9, "no real travel debit");
}

void approach_before_warp() {
    auto world = scenarios::make_lr5_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    if (world.active_spacecraft().docked()) world.try_toggle_docking();
    const auto& beacons = world.active_star_system().navigation_beacons;
    const auto earth = std::ranges::find(beacons, "Earth: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    const auto saturn = std::ranges::find(beacons, "Saturn: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    require(earth != beacons.end() && saturn != beacons.end(), "missing approach waypoints");
    auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    const auto id = ship.id;
    ship.body.position = ship.previous_position =
        earth->body.position + sim::Vec2{earth->activation_radius + 60.0, 0.0};
    ship.body.velocity = earth->body.velocity;
    const auto fuel = ship.fuel_mass;
    sim::AgentSimulation agents(world);
    require(agents.assign(id, {21, agents::Role::Scout, 0, {saturn->id}}, earth->id), "approach mission");
    agents.tick(0);
    require(!ship.warp_drive.active(), "warp cannot start outside the activation radius");
    for (travel::Tick tick = 1; tick < 12000 && !ship.warp_drive.active(); ++tick) {
        world.step(sim::constants::fixed_time_step, {});
        agents.tick(tick);
    }
    require(ship.warp_drive.active(), "bounded approach used by actual travel");
    require(ship.fuel_mass < fuel, "civilian approach must consume physical fuel");
}

void parallel_transit_and_closure() {
    auto world = scenarios::make_lr5_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    auto& first = sim::WorldGeometryFixture::active_ship_for_setup(world);
    const auto other = std::ranges::find_if(world.spacecrafts(), [&](const auto& ship) {
        return ship.id != first.id && ship.alive();
    });
    require(other != world.spacecrafts().end(), "second ship is missing");
    auto* second = sim::WorldGeometryFixture::find_ship_for_setup(world, other->id);
    if (first.docked()) world.try_toggle_docking();
    if (second->docked()) world.try_toggle_docking_for_ship(second->id);
    const auto& graph = world.route_graph();
    const auto gate = std::ranges::find_if(graph.edges(), [&](const auto& edge) {
        const auto* node = graph.find_node(edge.from_node_id);
        const auto* scene = node ? world.find_star_system_for_beacon(node->beacon_id) : nullptr;
        return edge.departure_gate_id && edge.available && edge.access_allowed && scene &&
            scene->id == first.current_system_id;
    });
    require(gate != graph.edges().end(), "M2 gate not present");
    const auto gate_id = gate->id;
    const auto* from = graph.find_node(gate->from_node_id);
    const auto* to = graph.find_node(gate->to_node_id);
    const auto* source = world.find_beacon(from->beacon_id);
    require(source && to && source->activation_radius > 100, "M2 gate endpoints invalid");
    for (const auto& edge : graph.edges()) {
        if (edge.id != gate_id && edge.from_node_id == from->id) {
            world.set_warp_edge_status(edge.id, false, false);
        }
    }

    first.body.position = first.previous_position = source->body.position;
    first.body.velocity = source->body.velocity;
    second->current_system_id = first.current_system_id;
    second->body.position = second->previous_position = source->body.position + sim::Vec2{95.0, 0.0};
    second->body.velocity = source->body.velocity;
    second->spacecraft_class = first.spacecraft_class;
    second->set_warp_energy(first.warp_energy_j);
    sim::AgentSimulation agents(world);
    require(agents.assign(first.id, {10, agents::Role::Cargo, from->beacon_id, {to->beacon_id}},
        from->beacon_id), "first gate assignment");
    require(agents.assign(second->id, {11, agents::Role::Cargo, from->beacon_id, {to->beacon_id}},
        from->beacon_id), "second gate assignment");
    bool closed = false;
    for (travel::Tick tick = 0; tick < 36000 && (!agents.complete(first.id) || !agents.complete(second->id)); ++tick) {
        if (!closed && first.warp_drive.execution.state == sim::WarpState::Transit &&
            second->warp_drive.execution.state == sim::WarpState::Transit)
            closed = world.set_warp_edge_status(gate_id, false, false);
        agents.tick(tick);
        world.step(sim::constants::fixed_time_step, {});
    }
    require(closed && agents.complete(first.id) && agents.complete(second->id),
        "both accepted agents finish after gate closure");
}

void service_or_safe_wait() {
    auto world = scenarios::make_lr5_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    require(ship.docked(), "seeded ship must begin at the station");
    const auto station = ship.docking->station_id;
    const auto& beacons = world.active_star_system().navigation_beacons;
    require(!beacons.empty(), "missing station waypoint");
    const auto beacon = beacons.front().id;
    ship.set_fuel(10);
    sim::AgentSimulation agents(world);
    require(agents.assign(ship.id, {2, agents::Role::Cargo, beacon, {beacon}}, beacon), "service assignment");
    agents.tick(0);
    require(!agents.complete(ship.id) && ship.fuel_mass == 10, "unsafe delivery ran without service");
    require(agents.add_service({station, beacon, 40, 0}), "service registration");
    require(agents.set_service_enabled(station, agents::ServiceKind::Refuel, false), "service closure");
    agents.tick(1);
    agents.tick(2);
    require(ship.fuel_mass == 10 && !agents.complete(ship.id), "unavailable service did not wait safely");
    require(agents.set_service_enabled(station, agents::ServiceKind::Refuel, true), "service reopening");
    for (travel::Tick tick = 3; tick < 400 && !agents.complete(ship.id); ++tick) {
        agents.tick(tick);
        world.step(sim::constants::fixed_time_step, {});
    }
    require(ship.fuel_mass == 50 && agents.complete(ship.id), "partial service did not resume cargo mission");
}

void station_repair_and_queue() {
    auto world = scenarios::make_lr5_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    auto& first = sim::WorldGeometryFixture::active_ship_for_setup(world);
    require(first.docking.has_value(), "station fixture starts docked");
    const auto reference = *first.docking;
    auto* station = &sim::WorldGeometryFixture::station_for_setup(world, reference.station_id);
    require(station != nullptr, "station fixture");
    const auto found = std::ranges::find(station->ports, reference.port_id, &sim::DockingPort::id);
    require(found != station->ports.end(), "fixture port");
    auto port = *found;
    const auto other = std::ranges::find_if(world.spacecrafts(), [&](const auto& ship) {
        return ship.id != first.id && ship.alive();
    });
    require(other != world.spacecrafts().end(), "second service customer");
    auto* second = sim::WorldGeometryFixture::find_ship_for_setup(world, other->id);
    if (second->docked()) world.try_toggle_docking_for_ship(second->id);
    require(world.try_toggle_docking().success, "undock for physical approach fixture");
    port.occupied_ship.reset();
    port.maximum_ship_length = std::max(first.length, second->length) + 10;
    port.dock_class = sim::DockClass::Heavy;
    port.corridor_half_width = std::max(first.bounding_radius, second->bounding_radius) + 35.0;
    station->ports = {port};
    const auto normal = station->world_direction(port.outward_normal);
    const auto point = station->world_point(port.local_position);
    const sim::Vec2 tangent{-normal.y, normal.x};
    const auto place = [&](sim::SpacecraftWrite& ship, double offset, double side) {
        ship.current_system_id = station->current_system_id;
        ship.body.position = ship.previous_position = point + normal * (offset + ship.length / 2.0) + tangent * side;
        ship.body.velocity = station->body.velocity;
        ship.body.angle = std::atan2(normal.y, normal.x);
        ship.body.angular_velocity = station->body.angular_velocity;
    };
    place(first, 270.0, 0.0);
    place(*second, 390.0, 120.0);
    std::vector<sim::Engine> service_engines = second->engines;
    for (auto& engine : service_engines) engine.specific_impulse = 1.0e8;
    sim::WorldGeometryFixture::equip_engines(world, second->id, std::move(service_engines));
    first.hit_points = first.maximum_hit_points * 0.1;
    second->set_fuel(10.0);
    const auto first_id = first.id;
    const auto second_id = second->id;
    const auto& beacons = world.active_star_system().navigation_beacons;
    const auto nearest = std::ranges::min_element(beacons, {}, [&](const auto& candidate) {
        return (candidate.body.position - station->body.position).length();
    });
    require(nearest != beacons.end(), "service waypoint must be local");
    const auto beacon = nearest->id;
    sim::AgentSimulation agents(world);
    require(agents.add_service({station->id, beacon, 40, 100}), "register fuel and repair");
    require(agents.assign(first_id, {41, agents::Role::Cargo, beacon, {beacon}}, beacon), "repair task");
    require(agents.assign(second_id, {42, agents::Role::Cargo, beacon, {beacon}}, beacon), "fuel task");
    world.set_ship_faction(first_id, 1);
    world.set_ship_faction(second_id, 2);
    world.set_station_policy(station->id, {factions::AccessPolicy::Allied, 1});
    world.diplomacy().set_allied(1, 2, true);
    require(world.station_access_for_ship(first_id, station->id)
        && world.station_access_for_ship(second_id, station->id), "station grants asymmetric traffic");

    bool approach = false;
    bool dock = false;
    travel::Tick tick = 0;
    for (; tick < 24000; ++tick) {
        agents.tick(tick);
        world.step(sim::constants::fixed_time_step, {});
        auto* repair = sim::WorldGeometryFixture::find_ship_for_setup(world, first_id);
        auto* fuel = sim::WorldGeometryFixture::find_ship_for_setup(world, second_id);
        require(repair && fuel, "station scenario ships intact");
        approach = approach || repair->docking_assist.has_value();
        dock = dock || (repair->docking && repair->docking->station_id == station->id);
        require(!(repair->docked() && fuel->docked()), "two ships cannot occupy one physical port");
        if (repair->hit_points > repair->maximum_hit_points * 0.2 && dock) break;
    }
    const auto* repaired = world.find_spacecraft(first_id);
    require(approach && dock && repaired && repaired->hit_points > repaired->maximum_hit_points * 0.2,
            "agent must approach, dock and repair through physical station");
    require(world.find_spacecraft(second_id)->fuel_mass == 10.0,
            "waiting ship must not gain fuel while repair occupies port");
    world.set_station_policy(station->id, {factions::AccessPolicy::Closed, 1});
    require(!world.station_access_for_ship(second_id, station->id)
        && world.find_spacecraft(first_id)->docked(), "revocation closes new dock, not existing mooring");
    require(agents.request_control(first_id, agents::Controller::Player), "take control for explicit undock");
    agents.tick(++tick);
    const auto permit = agents.inspect(first_id)->permit;
    require(agents.manual_docking(first_id, permit), "queue manual release of the physical port");
    agents.tick(++tick);
    world.step(sim::constants::fixed_time_step, {});
    world.set_station_policy(station->id, {factions::AccessPolicy::Allied, 1});

    require(!world.find_spacecraft(first_id)->docked(), "the shared port has actually been released");
    std::optional<double> fuel_before_service;
    for (const auto deadline = tick + 14000; tick < deadline && !fuel_before_service; ) {
        const auto previous_fuel = world.find_spacecraft(second_id)->fuel_mass;
        agents.tick(++tick);
        world.step(sim::constants::fixed_time_step, {});
        if (world.find_spacecraft(second_id)->fuel_mass > previous_fuel) fuel_before_service = previous_fuel;
    }
    const auto* refuelled = world.find_spacecraft(second_id);
    require(fuel_before_service && *fuel_before_service > 0 && *fuel_before_service < 10 &&
        refuelled && refuelled->docked() && refuelled->fuel_mass == *fuel_before_service + 40,
            "second ship must take the released port and receive the reserved partial refuel");
    require(refuelled->body.mass == refuelled->total_mass() &&
            refuelled->body.inertia == refuelled->moment_of_inertia(),
            "refuel publishes the ship mass and inertia");
}

void mixed_route() {
    std::istringstream catalog("id,galaxy,x,y,name\n10,7,0,0,Demo A\n20,7,3,4,Demo B\n30,7,9,4,Demo C\n");
    const auto region = worldgen::generate(worldgen::load_catalog(catalog), {44, 7, 0, 0, 7});
    auto world = scenarios::make_lr5_simulation(44);
    sim::WorldGeometryFixture::clear_asteroids(world);
    if (world.active_spacecraft().docked()) world.try_toggle_docking();
    auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    const sim::GeneratedRegionEntry bridge{scenarios::lr5_interstellar_entry, 7, 10, true, 1, 0, 0, {}};
    const auto refs = world.install_generated_region(region, {}, std::span{&bridge, 1U});
    const auto& beacons = world.active_star_system().navigation_beacons;
    const auto start = std::ranges::find(beacons, scenarios::lr5_interstellar_entry, [](const auto& object) -> decltype(auto) { return (object.id); });
    require(refs.size() == 3 && start != beacons.end(), "mixed route fixture");
    ship.body.position = ship.previous_position = start->body.position;
    ship.body.velocity = start->body.velocity;
    const auto entry = world.preview_warp_routes_to_beacon(refs[0].beacon_id);
    require(entry.success && world.start_warp_route(entry.routes.front()).success, "enter generated region");
    for (int step = 0; step < 3600 && ship.warp_drive.active(); ++step)
        world.step(sim::constants::fixed_time_step, {});
    require(ship.current_system_id == refs[0].system_id && !ship.warp_drive.active(), "enter safe region");
    const auto explicit_route = world.preview_warp_routes_to_beacon(refs[1].beacon_id);
    require(explicit_route.success, "open route exists");
    const auto closed_edge = explicit_route.routes.front().legs.front().edge;
    const auto before_departure = ship.warp_energy_j;
    const auto graph_size = world.route_graph().edges().size();
    sim::AgentSimulation agents(world);
    const auto id = ship.id;
    require(agents.assign(id, {33, agents::Role::Cargo, refs[0].beacon_id, {refs[2].beacon_id},
        worldgen::HybridProfile{{0, 1, 1}, {5, 2.5, 2000}}, true}, refs[0].beacon_id), "mixed mission");
    bool closed = false;
    bool free = false;
    bool fixed = false;
    for (travel::Tick tick = 0; tick < 12000 && !agents.complete(id); ++tick) {
        if (!closed && ship.warp_drive.execution.state == sim::WarpState::Opening &&
            ship.warp_drive.execution.route.legs.front().edge == closed_edge) {
            require(ship.warp_energy_j == before_departure, "opening is not admission");
            closed = world.set_warp_edge_status(closed_edge, false, true);
            require(closed, "close the chosen gate before admission");
        }
        agents.tick(tick);
        world.step(sim::constants::fixed_time_step, {});
        if (closed && ship.warp_drive.execution.issue == sim::WarpIssue::GateClosed) {
            require(ship.warp_energy_j == before_departure, "rejected unused segment must not debit");
        }
        if (ship.warp_drive.execution.state == sim::WarpState::Transit) {
            if (ship.warp_drive.execution.route.implicit_at(0)) free = true;
            else fixed = true;
        }
    }
    require(agents.complete(id) && closed && free && fixed && ship.current_system_id == refs[2].system_id,
            "agent must fly free and explicit segments to the task destination");
    require(world.route_graph().edges().size() == graph_size, "no implicit edge persisted");
}

void reconnaissance() {
    auto world = scenarios::make_lr5_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    if (world.active_spacecraft().docked()) world.try_toggle_docking();
    const auto& beacons = world.active_star_system().navigation_beacons;
    const auto earth = std::ranges::find(beacons, "Earth: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    const auto saturn = std::ranges::find(beacons, "Saturn: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    require(earth != beacons.end() && saturn != beacons.end(), "missing survey points");
    auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    const auto ship_id = ship.id;
    ship.body.position = ship.previous_position = earth->body.position;
    ship.body.velocity = earth->body.velocity;
    sim::Asteroid obstacle;
    obstacle.id = 999999;
    obstacle.current_system_id = ship.current_system_id;
    // Свободное препятствие: у него нет собственной заданной орбиты
    obstacle.motion = sim::AsteroidMotion::Gravitating;
    obstacle.body.position = obstacle.previous_position = earth->body.position + sim::Vec2{90.0, 0.0};
    obstacle.body.velocity = earth->body.velocity;
    sim::WorldGeometryFixture::insert_asteroid(world, obstacle);
    sim::AgentSimulation agents(world);
    require(agents.assign(ship_id, {3, agents::Role::Scout, 0, {earth->id, saturn->id}}, earth->id),
            "scout assignment");
    travel::Tick tick = 0;
    for (; tick < 36000 && agents.visited(ship_id).empty(); ++tick) {
        agents.tick(tick);
        world.step(sim::constants::fixed_time_step, {});
    }
    require(agents.visited(ship_id) == std::vector<std::uint32_t>{saturn->id},
            "local obstacle should make the scout visit the other point first");
    sim::WorldGeometryFixture::clear_asteroids(world);
    for (; tick < 72000 && !agents.complete(ship_id); ++tick) {
        agents.tick(tick);
        world.step(sim::constants::fixed_time_step, {});
    }
    require(agents.visited(ship_id) == std::vector<std::uint32_t>{saturn->id, earth->id},
            "scout should visit the deferred point after the obstruction is gone");
}

void deterministic_journal() {
    const auto run = [](const std::vector<unsigned>& frames) {
        auto world = scenarios::make_lr5_simulation(871);
        sim::WorldGeometryFixture::clear_asteroids(world);
        if (world.active_spacecraft().docked()) world.try_toggle_docking();
        auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
        const auto& beacons = world.active_star_system().navigation_beacons;
        const auto earth = std::ranges::find(beacons, "Earth: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
        const auto saturn = std::ranges::find(beacons, "Saturn: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
        require(earth != beacons.end() && saturn != beacons.end(), "journal fixture");
        ship.body.position = ship.previous_position = earth->body.position;
        ship.body.velocity = earth->body.velocity;
        sim::AgentSimulation agents(world);
        require(agents.assign(ship.id, {62, agents::Role::Cargo, earth->id, {saturn->id}}, earth->id),
            "journal mission");
        travel::Tick tick = 0;
        for (std::size_t frame = 0; tick < 36000 && !agents.complete(ship.id); ++frame) {
            for (unsigned step = 0; step < frames[frame % frames.size()] && tick < 36000 &&
                !agents.complete(ship.id); ++step) {
                agents.tick(tick++);
                world.step(sim::constants::fixed_time_step, {});
            }
        }
        require(agents.complete(ship.id) && !agents.trace().empty(), "nonempty deterministic journal");
        return agents.trace();
    };
    require(run({1}) == run({0, 0, 2, 8, 1, 4}), "frame pace, pause and acceleration changed fixed-tick decisions");
}

int main() {
    cargo();
    approach_before_warp();
    parallel_transit_and_closure();
    service_or_safe_wait();
    reconnaissance();
    mixed_route();
    station_repair_and_queue();
    deterministic_journal();
}
