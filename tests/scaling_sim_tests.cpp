#include "world_geometry_fixture.hpp"
#include "scenarios/lr5.hpp"
#include <sim/agents/agent_simulation.hpp>
#include <sim/fixed_step_driver.hpp>

#include <algorithm>
#include <stdexcept>
#include <tuple>

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

auto run(sim::CivilianSchedule schedule, double fps, double time_scale) {
    auto world = scenarios::make_lr5_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    if (world.active_spacecraft().docked()) world.try_toggle_docking();
    const auto& beacons = world.active_star_system().navigation_beacons;
    const auto origin = std::ranges::find(beacons, "Earth: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    const auto destination = std::ranges::find(beacons, "Saturn: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    require(origin != beacons.end() && destination != beacons.end(), "scene has no demo beacons");
    auto& ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    ship.body.position = ship.previous_position = origin->body.position;
    ship.body.velocity = origin->body.velocity;
    sim::AgentSimulation agents(world, schedule);
    require(agents.assign(ship.id, {1, agents::Role::Cargo, origin->id, {destination->id}}, origin->id),
            "cargo setup refused");
    bool revoked = false;
    sim::SimTick admitted{};
    sim::FixedStepDriver driver;
    const auto fixed_step = [&] {
        if (agents.complete(ship.id)) return;
        if (agents.detail(ship.id) == sim::CivilianDetail::EventDriven && !revoked) {
            admitted = world.tick();
            const auto leg = ship.warp_drive.execution.current_route_index;
            revoked = world.set_warp_edge_status(ship.warp_drive.execution.route.legs.at(leg).edge, false, false);
        }
        agents.tick(world.tick());
        world.step(sim::constants::fixed_time_step, {});
    };
    bool paused = false;
    while (world.tick() < 36'000 && !agents.complete(ship.id)) {
        if (!paused && world.tick() >= 700) {
            const auto prior = world.tick();
            driver.frame(123, 10, true, 900, fixed_step);
            require(prior == world.tick(), "paused travel advanced");
            paused = true;
        }
        driver.frame(1.0 / fps, time_scale, false, 150, fixed_step);
    }
    require(agents.complete(ship.id) && admitted && revoked, "cargo did not finish after revocation");
    return std::pair{
        std::tuple{world.tick(), admitted, ship.id, static_cast<std::uint32_t>(ship.current_system_id), ship.warp_energy_j,
                   ship.fuel_mass, agents.visited(ship.id)},
        agents.stats()
    };
}

void docked_aggregate() {
    auto world = scenarios::make_lr5_simulation(871);
    const auto found = std::ranges::find_if(world.spacecrafts(), [&](const auto& candidate) {
        return candidate.docked() && candidate.current_system_id != world.active_star_system_id_value();
    });
    require(found != world.spacecrafts().end(), "missing distant docked ship");
    const auto id = found->id;
    const auto* system = world.find_star_system(found->current_system_id);
    require(system && !system->navigation_beacons.empty(), "missing distant beacon");
    const auto beacon = system->navigation_beacons.front().id;
    auto* ship = sim::WorldGeometryFixture::find_ship_for_setup(world, id);
    ship->set_fuel(100);
    const auto original_dock = ship->docking.value();
    sim::AgentSimulation agents(world, {24, true});
    // A docked cargo ship may work at its explicitly registered depot,
    // but docking elsewhere in the scene does not satisfy a survey.
    require(agents.add_service({original_dock->station_id, beacon, 1'000, 20}),
            "register the remote depot");
    require(agents.assign(id, {91, agents::Role::Cargo, beacon, {beacon}}, beacon), "remote cargo assignment");
    const auto step = [&] {
        agents.tick(world.tick());
        world.step(sim::constants::fixed_time_step, {});
    };
    require(agents.detail(id) == sim::CivilianDetail::Aggregate, "docked remote can aggregate");
    for (unsigned i = 0; i < 80; ++i) step();
    require(agents.stats().deferred > 0 && agents.complete(id), "remote aggregate still completes task");
    const auto epoch = agents.inspect(id)->permit.epoch;
    require(agents.request_control(id, agents::Controller::Player), "remote handoff request");
    step();
    require(agents.inspect(id)->permit.epoch == epoch + 1 &&
        agents.detail(id) == sim::CivilianDetail::Detailed, "player handoff must promote at next boundary");
    require(agents.request_control(id, agents::Controller::Agent), "remote return request");
    step();
    require(agents.inspect(id)->permit.epoch == epoch + 2
        && ship->id == id && ship->fuel_mass == 100 && ship->docking.has_value()
        && ship->docking->port_id == original_dock->port_id, "handoff preserves dock and resources");
    ship->set_fuel(25);
    require(agents.detail(id) == sim::CivilianDetail::Detailed, "critical reserve cannot sleep");
}

}

int main() {
    const auto detailed = run({}, 30, 0.5);
    const auto scaled = run({24, true, true}, 144, 8.0);
    require(detailed.first == scaled.first, "scale profile changed route, deadline, IDs or resources");
    require(detailed.second.deferred == 0 && scaled.second.deferred > 0 && scaled.second.selected < detailed.second.selected,
            "event profile did not defer transit work");
    require(run({}, 30, 8.0).first == detailed.first &&
        run({24, true, true}, 144, 0.5).first == detailed.first,
        "an inverted frame-speed profile changed the authoritative outcome");
    docked_aggregate();
}
