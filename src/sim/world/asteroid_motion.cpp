#include "sim/simulation.hpp"

#include <cmath>
#include <stdexcept>

namespace sim {

template <class Rock>
bool Simulation::sample_static_asteroid(Rock& asteroid, double time) const {
    const auto* system = find_star_system(asteroid.current_system_id);
    const auto* parent = system ? find_celestial_body(*system, asteroid.orbit_parent_body_id) : nullptr;
    if (!parent || !std::isfinite(parent->mass) || parent->mass <= 0.0 ||
        !std::isfinite(asteroid.anchor_time)) {
        return false;
    }
    const double radius = asteroid.orbital_anchor.length();
    const double radius_cubed = std::pow(radius, 3.0);
    if (!std::isfinite(radius_cubed) || radius_cubed <= 0.0) {
        return false;
    }
    const double omega = std::sqrt(constants::gravitational_constant * parent->mass / radius_cubed);
    const double phase = omega * (time - asteroid.anchor_time);
    if (!std::isfinite(phase) || omega <= 0.0) {
        return false;
    }
    const auto offset = sim::rotated(asteroid.orbital_anchor, phase);
    const auto position = physical_celestial_position_at(system->id, parent->id, time) + offset;
    const auto velocity = physical_celestial_velocity_at(system->id, parent->id, time)
        + sim::perpendicular(offset) * omega;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(velocity.x) || !std::isfinite(velocity.y)) {
        return false;
    }
    asteroid.body.position = position;
    asteroid.body.velocity = velocity;
    return true;
}

template bool Simulation::sample_static_asteroid(Asteroid&, double) const;

void Simulation::update_asteroids(double time_step) {
    for (AsteroidWrite& asteroid : asteroid_list) {
        if (!asteroid.alive) {
            continue;
        }

        // Сохраняем прошлое положение для непрерывных столкновений
        asteroid.previous_position = asteroid.body.position;
        asteroid.previous_angle = asteroid.body.angle;

        if (asteroid.motion == AsteroidMotion::Static) {
            if (!sample_static_asteroid(asteroid, clock.time() + time_step)) {
                throw std::logic_error("asteroid: invalid static orbit in live world");
            }
            asteroid.body.angle = sim::normalize_angle(
                asteroid.body.angle + asteroid.body.angular_velocity * time_step
            );
            continue;
        }

        // Остальные астероиды интегрируются как свободные тела
        const bool use_gravity = asteroid.motion == AsteroidMotion::Gravitating;
        const sim::Vec2 gravity_before = use_gravity
            ? gravity_acceleration_for_system_at_time(
                asteroid.current_system_id,
                asteroid.body.position,
                clock.time()
            )
            : sim::Vec2{};
        const sim::Vec2 predicted = predicted_position(
            asteroid.body,
            time_step,
            gravity_before
        );
        const sim::Vec2 gravity_after = use_gravity
            ? gravity_acceleration_for_system_at_time(
                asteroid.current_system_id,
                predicted,
                clock.time() + time_step
            )
            : sim::Vec2{};

        asteroid.body.integrate_velocity_verlet(
            time_step,
            gravity_before,
            gravity_after
        );
    }
}

} // namespace sim
