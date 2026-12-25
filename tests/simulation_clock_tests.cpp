#include "world_geometry_fixture.hpp"
#include "support/test_world.hpp"
#include <sim/simulation.hpp>
#include <sim/fixed_step_driver.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

}

int main() {
    for (const int fps : {30, 60, 144}) {
        sim::FixedStepDriver driver;
        unsigned ticks = 0;
        for (int i = 0; i < fps; ++i) driver.frame(1.0 / fps, 2.0, false, 900, [&] { ++ticks; });
        require(ticks == 240 && !driver.behind(), "fixed ticks independent of frame rate");
    }
    sim::FixedStepDriver busy;
    unsigned executed{};
    const auto step = [&] { ++executed; };
    busy.frame(1.0, 1.0, false, 6, step);
    require(executed == 6 && busy.behind(), "budget drains only part of backlog");
    busy.frame(90.0, 2.0, true, 900, step);
    require(executed == 6 && busy.behind(), "pause neither consumes nor enqueues time");
    busy.frame(0.0, 1.0, false, 900, step);
    require(executed == 120 && !busy.behind(), "resume does not lose a scheduled tick");
    auto world = fixtures::port_simulation(831);
    const auto dt = sim::constants::fixed_time_step;
    require(world.tick() == 0 && world.time() == 0, "fresh clock");
    for (int i = 0; i < 120; ++i) world.step(dt, {});
    require(world.tick() == 120 && world.time() == 1, "exact fixed clock");
    world.step(0, {});
    world.step(std::numeric_limits<double>::quiet_NaN(), {});
    world.step(std::numeric_limits<double>::infinity(), {});
    require(world.tick() == 120 && world.time() == 1, "invalid and paused frames do not tick");
    world.step(dt / 2, {});
    require(world.tick() == 120, "fraction cannot run due events prematurely");
    world.step(dt / 2, {});
    require(world.tick() == 121 && std::abs(world.time() - 121 * dt) < 1e-14, "fractional legacy step");
    fixtures::reset_port_world(world, 831);
    require(world.tick() == 0 && world.time() == 0, "reset clock and queue");

    auto other = fixtures::port_simulation(831);
    const auto test_replenishment = [&](sim::Simulation& state) {
        state.enable_station_asteroid_fields(true);
        sim::WorldGeometryFixture::clear_asteroids(state);
        for (int i = 0; i < 80; ++i) state.step(dt, {});
    };
    test_replenishment(world);
    test_replenishment(other);
    require(!world.asteroids().empty() && world.asteroids().size() == other.asteroids().size(),
        "world-owned field must replenish from the scenario");
    for (std::size_t i = 0; i < world.asteroids().size(); ++i) {
        const auto& a = world.asteroids()[i];
        const auto& b = other.asteroids()[i];
        require(a.id == b.id && a.geometry_seed == b.geometry_seed &&
            a.body.position.x == b.body.position.x && a.body.position.y == b.body.position.y,
            "station fields have deterministic positions and stable identities");
    }

    const double radius = 30'000'000.0;
    const double parent = 2.0e24;
    const double n = std::sqrt(sim::constants::gravitational_constant * parent / (radius * radius * radius));
    const sim::Orbit orbit{radius, 0, 0, 0, 23};
    const auto quarter = orbit.epoch + sim::constants::pi / (2 * n);
    const auto position = sim::OrbitalMotionSystem::orbit_position(orbit, parent, quarter);
    const auto velocity = sim::OrbitalMotionSystem::orbit_velocity(orbit, parent, quarter);
    require(std::abs(position.x) < 1e-6 && std::abs(position.y - radius) < 1e-6,
        "analytic circular orbit point");
    require(std::abs(velocity.x + n * radius) < 1e-8 && std::abs(velocity.y) < 1e-8,
        "analytic circular orbit tangent");
}
