#include "world_geometry_fixture.hpp"
#include "support/test_world.hpp"
#include <iostream>
#include <support/strategy.hpp>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace {
void require(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}
} // namespace

enum class ResetCase { None, NewApproach, NewTicket };

void cancellation(ResetCase mode) {
    auto world = fixtures::port_simulation(871);
    sim::WorldGeometryFixture::clear_asteroids(world);
    auto &ship = sim::WorldGeometryFixture::active_ship_for_setup(world);
    require(ship.docking.has_value(), "initial physical dock");
    const auto station = ship.docking->station_id;
    const auto beacon = world.active_star_system().navigation_beacons.front().id;
    ship.set_fuel(10);
    sim::AgentSimulation controller(world);
    require(controller.assign(ship.id, {1, agents::Role::Cargo, beacon, {beacon}}, beacon), "assign");
    require(controller.add_service({station, beacon, 40, 0}), "register partial refuel");
    const auto step = [&] {
        controller.tick(world.tick());
        world.step(sim::constants::fixed_time_step, {});
    };
    for (unsigned i = 0; i < 10 && controller.inspection(ship.id)->action != agents::ActionKind::Refuel; ++i)
        step();
    require(controller.inspection(ship.id)->action == agents::ActionKind::Refuel && ship.fuel_mass == 10,
            "Refuel accepted but not committed");

    if (mode == ResetCase::None) {
        require(controller.cancel_service(ship.id) && !controller.cancel_service(ship.id) && ship.fuel_mass == 10,
                "F1 live cancellation is accepted exactly once and does not transfer fuel");
        return;
    }
    const auto id = ship.id;
    fixtures::reset_port_world(world, 871);
    auto *fresh = sim::WorldGeometryFixture::find_ship_for_setup(world, id);
    require(fresh && fresh->docked(), "new ship");
    if (mode == ResetCase::NewTicket) {
        sim::AgentSimulation next(world);
        fresh->set_fuel(10);
        require(next.assign(id, {2, agents::Role::Cargo, beacon, {beacon}}, beacon) &&
                    next.add_service({fresh->docking->station_id, beacon, 40, 0}),
                "F1 new session real service");
        const auto initial_permit = next.inspect(id)->permit;
        const auto advance = [&] {
            next.tick(world.tick());
            world.step(sim::constants::fixed_time_step, {});
        };
        for (unsigned i = 0; i < 10 && next.inspection(id)->action != agents::ActionKind::Refuel; ++i)
            advance();
        require(next.inspection(id)->action == agents::ActionKind::Refuel && fresh->fuel_mass == 10,
                "F1 new session has its own pending ticket");
        require(!controller.cancel_service(id), "F1 same ship ID is not a valid new-session capability");
        for (unsigned i = 0; i < 50; ++i)
            advance();
        require(fresh->fuel_mass == 50 && next.inspect(id)->permit == initial_permit && !next.cancel_service(id),
                "F1 new ticket survives, transfers once and keeps control");
        return;
    }
    const auto dock = *fresh->docking;
    world.try_toggle_docking_for_ship(id);
    fresh->body.position = fresh->body.position + sim::Vec2{100, 0};
    world.try_toggle_docking_for_ship(id, dock.station_id, true);
    std::cout << "real_assist=" << fresh->docking_assist.has_value();
    require(fresh->docking_assist.has_value(), "assist");
    std::cout << " stale_inspection=" << (controller.inspect(id).has_value())
              << " before=" << fresh->docking_assist.has_value();
    const auto accepted = controller.cancel_service(id);
    require(!accepted && fresh->docking_assist, "F1 stale cancellation cannot disrupt live assistance");
    require(!controller.set_service_enabled(station, agents::ServiceKind::Refuel, false) &&
                !controller.add_service({station, beacon, 40, 0}) && !controller.add_depot({beacon, beacon}, 1, 2, 1),
            "F1 all stale bool configuration intentions fail before writes");
    try {
        controller.configure_strategy(2);
        require(false, "F1 stale strategy cannot be configured");
    } catch (const std::logic_error &) {
    }
    require(fresh->docking_assist.has_value() && fresh->id == id, "F1 new session body remains untouched");
}

static_assert(std::is_copy_constructible_v<sim::Simulation>);
static_assert(!std::is_copy_assignable_v<sim::Simulation>);
static_assert(!std::is_move_assignable_v<sim::Simulation>);

static void independent_snapshot() {
    auto world = fixtures::port_simulation(871);
    const auto id = world.active_spacecraft_id_value();
    const auto generation = world.session_generation();
    const auto& original_ship = world.active_spacecraft();
    sim::Simulation copy(std::move(world));
    require(world.find_spacecraft(id) == &original_ship &&
            copy.find_spacecraft(id) == &copy.active_spacecraft() &&
            copy.find_spacecraft(id) != &original_ship, "R1 snapshot owns its indexed entities");
    copy.step(sim::constants::fixed_time_step, {});
    require(world.tick() == 0 && copy.tick() == 1, "R1 independent clocks");
    fixtures::reset_port_world(copy, 42);
    require(world.session_generation() == generation && copy.session_generation() != generation &&
            world.find_spacecraft(id) == &original_ship, "R1 reset does not affect source");
}

int main() {
    independent_snapshot();
    cancellation(ResetCase::None);
    cancellation(ResetCase::NewApproach);
    cancellation(ResetCase::NewTicket);
}
