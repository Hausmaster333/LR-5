#pragma once

namespace sim {

template <bool ReadOnly>
BodyView<ReadOnly>::operator RigidBody2D() const {
    return {position, velocity, angle, angular_velocity, mass, inertia, accumulated_force, accumulated_torque};
}

// Очищает накопленные силы и моменты
template <bool ReadOnly>
void BodyView<ReadOnly>::clear_accumulators() requires (!ReadOnly) {
    accumulated_force = {};
    accumulated_torque = 0.0;
}

// Добавляет силу к телу
template <bool ReadOnly>
void BodyView<ReadOnly>::apply_force(const sim::Vec2& force) requires (!ReadOnly) {
    accumulated_force += force;
}

// Добавляет силу в мировой точке
template <bool ReadOnly>
void BodyView<ReadOnly>::apply_force_at_point(const sim::Vec2& force, const sim::Vec2& world_point) requires (!ReadOnly) {
    // Сила двигает центр масс и создает момент на плече
    accumulated_force += force;
    accumulated_torque += cross(world_point - position, force);
}

// Прикладывает импульс в мировой точке
template <bool ReadOnly>
void BodyView<ReadOnly>::apply_impulse_at_point(
    const sim::Vec2& impulse,
    const sim::Vec2& world_point
) requires (!ReadOnly) {
    if (mass <= 0.0 || inertia <= 0.0) {
        return;
    }

    // Линейная часть импульса меняет скорость центра масс
    velocity += impulse / mass;

    // Импульс на плече меняет угловую скорость
    angular_velocity += cross(world_point - position, impulse) / inertia;
}

// Интегрирует движение методом Velocity Verlet
template <bool ReadOnly>
void BodyView<ReadOnly>::integrate_velocity_verlet(
    double time_step,
    const sim::Vec2& gravity_before,
    const sim::Vec2& gravity_after
) requires (!ReadOnly) {
    if (mass <= 0.0 || inertia <= 0.0) {
        return;
    }

    // Гравитация считается в начале и конце шага
    const sim::Vec2 constant_acceleration = accumulated_force / mass;
    const sim::Vec2 acceleration_before = constant_acceleration + gravity_before;
    const sim::Vec2 acceleration_after = constant_acceleration + gravity_after;
    const double angular_acceleration = accumulated_torque / inertia;

    // Сначала обновляем положение и угол
    position += velocity * time_step + acceleration_before * (0.5 * time_step * time_step);
    angle = sim::normalize_angle(angle + angular_velocity * time_step + 0.5 * angular_acceleration * time_step * time_step);

    // Затем обновляем линейную и угловую скорость
    velocity += (acceleration_before + acceleration_after) * (0.5 * time_step);
    angular_velocity += angular_acceleration * time_step;
}

} // namespace sim
