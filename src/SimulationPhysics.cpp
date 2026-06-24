#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

// Ограничивает длину вектора
sim::Vec2 Simulation::limited(const sim::Vec2& value, double maximum_length) {
    const double value_length = value.length();

    if (value_length <= maximum_length || value_length <= 1e-12) {
        return value;
    }

    return value * (maximum_length / value_length);
}

// Возвращает угол направления
double Simulation::angle_of(const sim::Vec2& direction) {
    return std::atan2(direction.y, direction.x);
}

// Предсказывает положение в конце шага
sim::Vec2 Simulation::predicted_position(
    const RigidBody2D& body,
    double time_step,
    const sim::Vec2& gravity_before
) {
    const sim::Vec2 constant_acceleration = body.mass > 0.0
        ? body.accumulated_force / body.mass
        : sim::Vec2{};

    return body.position
        + body.velocity * time_step
        + (gravity_before + constant_acceleration) * (0.5 * time_step * time_step);
}

// Очищает накопленные силы и моменты
void RigidBody2D::clear_accumulators() {
    accumulated_force = {};
    accumulated_torque = 0.0;
}

// Добавляет силу к телу
void RigidBody2D::apply_force(const sim::Vec2& force) {
    accumulated_force += force;
}

// Добавляет силу в мировой точке
void RigidBody2D::apply_force_at_point(const sim::Vec2& force, const sim::Vec2& world_point) {
    accumulated_force += force;
    accumulated_torque += cross(world_point - position, force);
}

// Прикладывает импульс в мировой точке
void RigidBody2D::apply_impulse_at_point(
    const sim::Vec2& impulse,
    const sim::Vec2& world_point
) {
    if (mass <= 0.0 || inertia <= 0.0) {
        return;
    }

    velocity += impulse / mass;
    angular_velocity += cross(world_point - position, impulse) / inertia;
}

// Интегрирует движение методом Velocity Verlet
void RigidBody2D::integrate_velocity_verlet(
    double time_step,
    const sim::Vec2& gravity_before,
    const sim::Vec2& gravity_after
) {
    if (mass <= 0.0 || inertia <= 0.0) {
        return;
    }

    // Гравитация считается в начале и конце шага
    const sim::Vec2 constant_acceleration = accumulated_force / mass;
    const sim::Vec2 acceleration_before = constant_acceleration + gravity_before;
    const sim::Vec2 acceleration_after = constant_acceleration + gravity_after;
    const double angular_acceleration = accumulated_torque / inertia;

    position += velocity * time_step + acceleration_before * (0.5 * time_step * time_step);
    angle = sim::normalize_angle(angle + angular_velocity * time_step + 0.5 * angular_acceleration * time_step * time_step);

    velocity += (acceleration_before + acceleration_after) * (0.5 * time_step);
    angular_velocity += angular_acceleration * time_step;
}

// Возвращает расход топлива двигателя
double Engine::mass_flow_at_full_thrust() const {
    if (specific_impulse <= 0.0) {
        return 0.0;
    }

    return maximum_thrust / (specific_impulse * constants::standard_gravity);
}

// Возвращает полную массу корабля
double Spacecraft::total_mass() const {
    return dry_mass
        + fuel_mass
        + standard_ammo * standard_missile.wet_mass
        + homing_ammo * homing_missile.wet_mass
        + railgun_ammo * railgun.projectile_mass;
}

// Возвращает момент инерции корабля
double Spacecraft::moment_of_inertia() const {
    const double ammunition_mass = standard_ammo * standard_missile.wet_mass
        + homing_ammo * homing_missile.wet_mass
        + railgun_ammo * railgun.projectile_mass;

    const double hull = dry_mass * (length * length + width * width) / 12.0;
    const double fuel = fuel_mass * (
        0.45 * length * 0.45 * length
        + 0.35 * width * 0.35 * width
    ) / 12.0;
    const double ammunition = ammunition_mass * (
        0.30 * length * 0.30 * length
        + 0.25 * width * 0.25 * width
    ) / 12.0;

    return std::max(1.0, hull + fuel + ammunition);
}

// Возвращает расход топлива ракеты
double Missile::mass_flow_at_full_thrust() const {
    if (specific_impulse <= 0.0) {
        return 0.0;
    }

    return maximum_thrust / (specific_impulse * constants::standard_gravity);
}

// Возвращает угол движения Сатурна и Пана
double Simulation::pan_angle_at(double time) const {
    return pan_angular_velocity * time;
}

// Возвращает положение Сатурна
sim::Vec2 Simulation::saturn_position_at(double time) const {
    const double barycentric_radius = constants::pan_orbital_radius
        * constants::pan_mass / (constants::saturn_mass + constants::pan_mass);
    const double angle = pan_angle_at(time);

    return {
        -barycentric_radius * std::cos(angle),
        -barycentric_radius * std::sin(angle)
    };
}

// Возвращает скорость Сатурна
sim::Vec2 Simulation::saturn_velocity_at(double time) const {
    return sim::perpendicular(saturn_position_at(time)) * pan_angular_velocity;
}

// Возвращает положение Пана
sim::Vec2 Simulation::pan_position_at(double time) const {
    const double barycentric_radius = constants::pan_orbital_radius
        * constants::saturn_mass / (constants::saturn_mass + constants::pan_mass);
    const double angle = pan_angle_at(time);

    return {
        barycentric_radius * std::cos(angle),
        barycentric_radius * std::sin(angle)
    };
}

// Возвращает скорость Пана
sim::Vec2 Simulation::pan_velocity_at(double time) const {
    return sim::perpendicular(pan_position_at(time)) * pan_angular_velocity;
}

// Обновляет положение Сатурна и Пана
void Simulation::update_gravity_sources() {
    gravity_sources[0].previous_position = gravity_sources[0].position;
    gravity_sources[0].position = saturn_position_at(simulation_time);
    gravity_sources[0].velocity = saturn_velocity_at(simulation_time);

    gravity_sources[1].previous_position = gravity_sources[1].position;
    gravity_sources[1].position = pan_position_at(simulation_time);
    gravity_sources[1].velocity = pan_velocity_at(simulation_time);
}

// Вычисляет общее ускорение гравитации
sim::Vec2 Simulation::gravity_acceleration_at_time(
    const sim::Vec2& position,
    double time,
    bool include_saturn,
    bool include_pan
) const {
    sim::Vec2 acceleration;

    if (include_saturn && gravity_sources[0].enabled) {
        const sim::Vec2 delta = saturn_position_at(time) - position;
        const double distance_squared = std::max(
            delta.length_squared(),
            constants::saturn_mean_radius * constants::saturn_mean_radius
        );

        acceleration += delta.normalized()
            * (constants::gravitational_constant * constants::saturn_mass / distance_squared);
    }

    if (include_pan && gravity_sources[1].enabled) {
        const sim::Vec2 delta = pan_position_at(time) - position;
        const double distance_squared = std::max(
            delta.length_squared(),
            constants::pan_mean_radius * constants::pan_mean_radius
        );

        acceleration += delta.normalized()
            * (constants::gravitational_constant * constants::pan_mass / distance_squared);
    }

    return acceleration;
}

// Возвращает текущее ускорение гравитации
sim::Vec2 Simulation::gravity_acceleration_at(
    const sim::Vec2& position,
    bool include_saturn,
    bool include_pan
) const {
    return gravity_acceleration_at_time(
        position,
        simulation_time,
        include_saturn,
        include_pan
    );
}

// Возвращает скорость круговой орбиты
sim::Vec2 Simulation::circular_orbit_velocity_at(const sim::Vec2& position) const {
    const sim::Vec2 relative_position = position - saturn_position_at(simulation_time);
    const double radius = relative_position.length();

    if (radius <= constants::saturn_mean_radius) {
        return {};
    }

    const double speed = std::sqrt(
        constants::gravitational_constant * constants::saturn_mass / radius
    );

    return saturn_velocity_at(simulation_time)
        + sim::perpendicular(relative_position).normalized() * speed;
}

// Вычисляет элементы орбиты
OrbitalElements Simulation::orbital_elements(const RigidBody2D& body) const {
    OrbitalElements result;
    const sim::Vec2 relative_position = body.position
        - saturn_position_at(simulation_time);
    const sim::Vec2 relative_velocity = body.velocity
        - saturn_velocity_at(simulation_time);
    const double radius = relative_position.length();
    const double gravitational_parameter = constants::gravitational_constant
        * constants::saturn_mass;

    if (radius <= 1.0) {
        return result;
    }

    const double velocity_squared = relative_velocity.length_squared();
    const double angular_momentum = cross(relative_position, relative_velocity);
    result.specific_energy = 0.5 * velocity_squared - gravitational_parameter / radius;

    if (std::abs(result.specific_energy) > 1e-12) {
        result.semi_major_axis = -gravitational_parameter / (2.0 * result.specific_energy);
    }

    const double eccentricity_squared = std::max(
        0.0,
        1.0
        + 2.0 * result.specific_energy * angular_momentum * angular_momentum
            / (gravitational_parameter * gravitational_parameter)
    );

    result.eccentricity = std::sqrt(eccentricity_squared);
    result.periapsis = result.semi_major_axis * (1.0 - result.eccentricity);
    result.apoapsis = result.semi_major_axis * (1.0 + result.eccentricity);

    const double target_phase = pan_angle_at(simulation_time)
        + station_state.target_phase_offset;
    const double current_phase = angle_of(
        station_state.structural_origin() - saturn_position_at(simulation_time)
    );
    result.phase_error_distance = sim::normalize_angle(target_phase - current_phase)
        * station_state.target_orbital_radius;

    return result;
}

// Обновляет движение астероидов
void Simulation::update_asteroids(double time_step) {
    for (Asteroid& asteroid : asteroid_list) {
        if (!asteroid.alive) {
            continue;
        }

        asteroid.previous_position = asteroid.body.position;

        if (asteroid.motion == AsteroidMotion::Static) {
            const double radius = asteroid.orbital_anchor.length();
            const double angular_velocity = std::sqrt(
                constants::gravitational_constant * constants::saturn_mass
                / std::pow(radius, 3.0)
            );
            const double angle = angular_velocity
                * (simulation_time + time_step - asteroid.anchor_time);

            const sim::Vec2 relative_position = sim::rotated(asteroid.orbital_anchor, angle);
            asteroid.body.position = saturn_position_at(simulation_time + time_step)
                + relative_position;
            asteroid.body.velocity = saturn_velocity_at(simulation_time + time_step)
                + sim::perpendicular(relative_position) * angular_velocity;
            asteroid.body.angle = sim::normalize_angle(
                asteroid.body.angle + asteroid.body.angular_velocity * time_step
            );
            continue;
        }

        const bool use_gravity = asteroid.motion == AsteroidMotion::Gravitating;
        const sim::Vec2 gravity_before = use_gravity
            ? gravity_acceleration_at_time(
                asteroid.body.position,
                simulation_time,
                true,
                true
            )
            : sim::Vec2{};
        const sim::Vec2 predicted = predicted_position(
            asteroid.body,
            time_step,
            gravity_before
        );
        const sim::Vec2 gravity_after = use_gravity
            ? gravity_acceleration_at_time(
                predicted,
                simulation_time + time_step,
                true,
                true
            )
            : sim::Vec2{};

        asteroid.body.integrate_velocity_verlet(
            time_step,
            gravity_before,
            gravity_after
        );
    }
}

// Возвращает скорость мировой точки тела
sim::Vec2 Simulation::point_velocity(
    const RigidBody2D& body,
    const sim::Vec2& world_point
) const {
    return body.velocity
        + sim::perpendicular(world_point - body.position) * body.angular_velocity;
}

// Возвращает скорость точки станции
sim::Vec2 Simulation::station_point_velocity(const sim::Vec2& world_point) const {
    return point_velocity(station_state.body, world_point);
}

} // namespace sim
