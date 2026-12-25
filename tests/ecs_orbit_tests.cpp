#include "sim/physics/constants.hpp"
#include <ecs/ecs.hpp>
#include "sim/physics/rigid_body.hpp"

#include <cmath>
#include <iostream>

namespace {

struct LocalMotion {};
struct InTransit { int destination; };

int check_orbit(double mu, double radius, double dt) {
    auto gravity = [mu](sim::Vec2 position) {
        return -position.normalized() * (mu / position.length_squared());
    };
    auto advance_local_bodies = [&](ecs::Registry& registry) {
        int advanced = 0;
        for (auto [entity, body, local] : registry.view<sim::RigidBody2D, LocalMotion>()) {
            const auto before = gravity(body.position);
            const auto predicted = body.position + body.velocity * dt + before * (0.5 * dt * dt);
            body.clear_accumulators();
            body.integrate_velocity_verlet(dt, before, gravity(predicted));
            ++advanced;
        }
        return advanced;
    };
    ecs::Registry registry;
    const auto ship = registry.create();
    const auto other = registry.create();
    sim::RigidBody2D initial;
    initial.position = {radius, 0.0};
    initial.velocity = {0.0, std::sqrt(mu / radius)};
    registry.emplace<sim::RigidBody2D>(ship, initial);
    registry.emplace<sim::RigidBody2D>(other, initial);
    registry.emplace<LocalMotion>(ship);
    registry.emplace<LocalMotion>(other);

    // Удаляем первый элемент пула, чтобы проверить перенос последнего на его место.
    ecs::EntityCommandBuffer changes;
    for (auto [entity, local] : registry.view<LocalMotion>()) {
        if (entity == ship) {
            changes.remove<LocalMotion>(ship);
            changes.emplace<InTransit>(ship, InTransit{7});
        }
    }
    const auto departure = changes.apply(registry);
    if (departure.size() != 2 || !departure[0].is_applied() || !departure[1].is_applied()) {
        std::cerr << "Departure failed\n";
        return 1;
    }

    const double period = 2.0 * sim::constants::pi * std::sqrt(radius * radius * radius / mu);
    const int steps = static_cast<int>(std::ceil(period / dt));
    for (int step = 0; step < steps; ++step) {
        if (advance_local_bodies(registry) != 1) {
            std::cerr << "Wrong number of active bodies\n";
            return 1;
        }
    }
    const auto& orbit = registry.get<sim::RigidBody2D>(other);
    const double energy = 0.5 * orbit.velocity.length_squared() - mu / orbit.position.length();
    const double initial_energy = -0.5 * mu / radius;
    if (!((orbit.position - initial.position).length() / radius < 2.0e-3
          && std::abs((energy - initial_energy) / initial_energy) < 2.0e-7)) {
        std::cerr << "Control orbit did not close or lost energy\n";
        return 1;
    }

    const auto& paused = registry.get<sim::RigidBody2D>(ship);
    if (registry.get<InTransit>(ship).destination != 7
        || (paused.position - initial.position).length_squared() != 0.0
        || (paused.velocity - initial.velocity).length_squared() != 0.0) {
        std::cerr << "Transit body was integrated locally\n";
        return 1;
    }
    changes.remove<InTransit>(ship);
    changes.emplace<LocalMotion>(ship);
    const auto arrival = changes.apply(registry);
    if (arrival.size() != 2 || !arrival[0].is_applied() || !arrival[1].is_applied()
        || !registry.valid(ship) || registry.has<InTransit>(ship)
        || advance_local_bodies(registry) != 2
        || !(registry.get<sim::RigidBody2D>(ship).position.y > 0.0)) {
        std::cerr << "Failed to resume local motion with the original handle\n";
        return 1;
    }
    return 0;
}

} // namespace

int main() {
    return check_orbit(sim::constants::gravitational_constant * 5e26, 1.4e8, 10)
        || check_orbit(3.986e14, 7e6, 1);
}
