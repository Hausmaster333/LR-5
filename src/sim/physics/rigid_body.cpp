#include "sim/physics/body_components.hpp"

namespace sim {

void RigidBody2D::clear_accumulators() {
    BodyView<false>{position, velocity, angle, angular_velocity, mass, inertia,
        accumulated_force, accumulated_torque}.clear_accumulators();
}

void RigidBody2D::apply_force(const sim::Vec2& force) {
    BodyView<false>{position, velocity, angle, angular_velocity, mass, inertia,
        accumulated_force, accumulated_torque}.apply_force(force);
}

void RigidBody2D::apply_force_at_point(const sim::Vec2& force, const sim::Vec2& world_point) {
    BodyView<false>{position, velocity, angle, angular_velocity, mass, inertia,
        accumulated_force, accumulated_torque}.apply_force_at_point(force, world_point);
}

void RigidBody2D::apply_impulse_at_point(
    const sim::Vec2& impulse,
    const sim::Vec2& world_point
) {
    BodyView<false>{position, velocity, angle, angular_velocity, mass, inertia,
        accumulated_force, accumulated_torque}.apply_impulse_at_point(impulse, world_point);
}

void RigidBody2D::integrate_velocity_verlet(
    double time_step,
    const sim::Vec2& gravity_before,
    const sim::Vec2& gravity_after
) {
    BodyView<false>{position, velocity, angle, angular_velocity, mass, inertia,
        accumulated_force, accumulated_torque}.integrate_velocity_verlet(time_step, gravity_before, gravity_after);
}

} // namespace sim
