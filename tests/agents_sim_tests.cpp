#include <sim/agent_simulation.hpp>

#include <algorithm>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

}

void cargo() {
    sim::Simulation world(871);
    world.asteroids().clear();
    if (world.active_spacecraft().docked()) world.try_toggle_docking();
    const auto& beacons = world.active_star_system().navigation_beacons;
    const auto earth = std::ranges::find(beacons, "Earth: beacon 1", &sim::NavigationBeacon::name);
    const auto saturn = std::ranges::find(beacons, "Saturn: beacon 1", &sim::NavigationBeacon::name);
    require(earth != beacons.end() && saturn != beacons.end(), "missing scenario beacons");
    auto& ship = world.active_spacecraft();
    const auto ship_id = ship.id;
    ship.body.position = ship.previous_position = earth->body.position;
    ship.body.velocity = earth->body.velocity;
    sim::AgentSimulation agents(world);
    require(agents.assign(ship_id, {1, agents::Role::Cargo, earth->id, {saturn->id}}, earth->id),
            "assignment refused");
    bool took_control = false;
    bool returned = false;
    const auto original = agents.inspect(ship_id)->control.permit();
    for (travel::Tick tick = 0; tick < 36000 && !agents.complete(ship_id); ++tick) {
        if (ship.warp_drive.state == sim::WarpState::Transit && !took_control) {
            require(agents.request_control(ship_id, agents::Controller::Player), "request player control");
            require(world.set_warp_edge_status(ship.warp_drive.route.legs.front().edge, false, false),
                "close already admitted segment");
            took_control = true;
        } else if (took_control && !returned && !ship.warp_drive.active()) {
            require(agents.request_control(ship_id, agents::Controller::Agent), "request agent control");
            returned = true;
        }
        agents.tick(tick);
        if (took_control && !returned) {
            require(agents.inspect(ship_id)->control.permit().owner == agents::Controller::Player,
                "player did not get ownership at tick boundary");
        }
        world.step(sim::constants::fixed_time_step, {});
    }
    require(agents.complete(ship_id) && took_control && returned, "cargo did not arrive via the simulator");
    require(!agents.inspect(ship_id)->control.allows(original), "stale controller epoch should be invalid");
    require(world.find_spacecraft(ship_id)->warp_energy_j < 1.0e9, "no real travel debit");
}

void queue_and_closure() {
    sim::Simulation world(871);
    world.asteroids().clear();
    auto& first = world.active_spacecraft();
    const auto other = std::ranges::find_if(world.spacecrafts(), [&](const auto& ship) {
        return ship.id != first.id && ship.alive();
    });
    require(other != world.spacecrafts().end(), "second ship is missing");
    auto* second = world.find_spacecraft(other->id);
    if (first.docked()) world.try_toggle_docking();
    if (second->docked()) world.try_toggle_docking_for_ship(second->id);
    const auto& graph = world.route_graph();
    const auto gate = std::ranges::find_if(graph.edges(), [&](const auto& edge) {
        const auto* node = graph.find_node(edge.from_node_id);
        const auto* scene = node ? world.find_star_system_for_beacon(node->beacon_id) : nullptr;
        return edge.gate_id && edge.available && edge.access_allowed && scene &&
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
    second->warp_energy_j = first.warp_energy_j;
    sim::AgentSimulation agents(world);
    require(agents.assign(first.id, {10, agents::Role::Cargo, from->beacon_id, {to->beacon_id}},
        from->beacon_id), "first gate assignment");
    require(agents.assign(second->id, {11, agents::Role::Cargo, from->beacon_id, {to->beacon_id}},
        from->beacon_id), "second gate assignment");
    const auto initial_energy = second->warp_energy_j;
    bool waited = false;
    bool closed = false;
    for (travel::Tick tick = 0; tick < 36000 && !agents.complete(first.id); ++tick) {
        if (second->warp_drive.issue == sim::WarpIssue::WaitingGate && !closed) {
            require(first.warp_drive.state == sim::WarpState::Transit, "wait without first admitted ship");
            waited = true;
            closed = world.set_warp_edge_status(gate_id, false, false);
        }
        agents.tick(tick);
        world.step(sim::constants::fixed_time_step, {});
    }
    require(waited && closed && agents.complete(first.id), "first ship did not pass gate closure");
    require(!agents.complete(second->id) && second->warp_energy_j == initial_energy,
            "waiting ship must not pay for the closed gate");
}

void service_or_safe_wait() {
    sim::Simulation world(871);
    world.asteroids().clear();
    auto& ship = world.active_spacecraft();
    require(ship.docked(), "seeded ship must begin at the station");
    const auto station = ship.docking->station_id;
    const auto& beacons = world.active_star_system().navigation_beacons;
    require(!beacons.empty(), "missing station waypoint");
    const auto beacon = beacons.front().id;
    ship.fuel_mass = 10;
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

void reconnaissance() {
    sim::Simulation world(871);
    world.asteroids().clear();
    if (world.active_spacecraft().docked()) world.try_toggle_docking();
    const auto& beacons = world.active_star_system().navigation_beacons;
    const auto earth = std::ranges::find(beacons, "Earth: beacon 1", &sim::NavigationBeacon::name);
    const auto saturn = std::ranges::find(beacons, "Saturn: beacon 1", &sim::NavigationBeacon::name);
    require(earth != beacons.end() && saturn != beacons.end(), "missing survey points");
    auto& ship = world.active_spacecraft();
    const auto ship_id = ship.id;
    ship.body.position = ship.previous_position = earth->body.position;
    ship.body.velocity = earth->body.velocity;
    sim::Asteroid obstacle;
    obstacle.id = 999999;
    obstacle.current_system_id = ship.current_system_id;
    obstacle.body.position = obstacle.previous_position = earth->body.position + sim::Vec2{90.0, 0.0};
    obstacle.body.velocity = earth->body.velocity;
    world.asteroids().push_back(obstacle);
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
    world.asteroids().clear();
    for (; tick < 72000 && !agents.complete(ship_id); ++tick) {
        agents.tick(tick);
        world.step(sim::constants::fixed_time_step, {});
    }
    require(agents.visited(ship_id) == std::vector<std::uint32_t>{saturn->id, earth->id},
            "scout should visit the deferred point after the obstruction is gone");
}

int main() {
    cargo();
    queue_and_closure();
    service_or_safe_wait();
    reconnaissance();
}
