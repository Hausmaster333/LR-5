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
    // Учитываем постоянные силы текущего шага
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
    // Сила двигает центр масс и создает момент на плече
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

    // Линейная часть импульса меняет скорость центра масс
    velocity += impulse / mass;

    // Импульс на плече меняет угловую скорость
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

    // Сначала обновляем положение и угол
    position += velocity * time_step + acceleration_before * (0.5 * time_step * time_step);
    angle = sim::normalize_angle(angle + angular_velocity * time_step + 0.5 * angular_acceleration * time_step * time_step);

    // Затем обновляем линейную и угловую скорость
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
    // Считаем массу оставшегося боезапаса
    const double ammunition_mass = standard_ammo * standard_missile.wet_mass
        + homing_ammo * homing_missile.wet_mass
        + railgun_ammo * railgun.projectile_mass;

    // Складываем инерцию корпуса, топлива и боезапаса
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
    const sim::Vec2 system_origin = saturn_body_id != 0
        ? celestial_position_at(saturn_body_id, time)
        : sim::Vec2{};

    return system_origin + sim::Vec2{
        -barycentric_radius * std::cos(angle),
        -barycentric_radius * std::sin(angle)
    };
}

// Возвращает скорость Сатурна
sim::Vec2 Simulation::saturn_velocity_at(double time) const {
    const sim::Vec2 system_velocity = saturn_body_id != 0
        ? celestial_velocity_at(saturn_body_id, time)
        : sim::Vec2{};
    const sim::Vec2 local_position = saturn_position_at(time)
        - (saturn_body_id != 0 ? celestial_position_at(saturn_body_id, time) : sim::Vec2{});

    return system_velocity + sim::perpendicular(local_position) * pan_angular_velocity;
}

// Возвращает положение Пана
sim::Vec2 Simulation::pan_position_at(double time) const {
    const double barycentric_radius = constants::pan_orbital_radius
        * constants::saturn_mass / (constants::saturn_mass + constants::pan_mass);
    const double angle = pan_angle_at(time);
    const sim::Vec2 system_origin = saturn_body_id != 0
        ? celestial_position_at(saturn_body_id, time)
        : sim::Vec2{};

    return system_origin + sim::Vec2{
        barycentric_radius * std::cos(angle),
        barycentric_radius * std::sin(angle)
    };
}

// Возвращает скорость Пана
sim::Vec2 Simulation::pan_velocity_at(double time) const {
    const sim::Vec2 system_velocity = saturn_body_id != 0
        ? celestial_velocity_at(saturn_body_id, time)
        : sim::Vec2{};
    const sim::Vec2 local_position = pan_position_at(time)
        - (saturn_body_id != 0 ? celestial_position_at(saturn_body_id, time) : sim::Vec2{});

    return system_velocity + sim::perpendicular(local_position) * pan_angular_velocity;
}

// Обновляет положение Сатурна и Пана
void Simulation::update_gravity_sources() {
    // Обновляем оба источника для текущего времени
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
    const StarSystem& active_system = active_star_system();

    if (active_system.name != "Solar System") {
        for (const CelestialBody& body : active_system.celestial_bodies) {
            if (body.type != CelestialBodyType::Star
                && body.type != CelestialBodyType::Planet) {
                continue;
            }

            const sim::Vec2 delta = body.body.position - position;
            const double distance_squared = std::max(
                delta.length_squared(),
                body.radius * body.radius
            );

            if (distance_squared <= 0.0) {
                continue;
            }

            acceleration += delta.normalized()
                * (constants::gravitational_constant * body.mass / distance_squared);
        }

        return acceleration;
    }

    if (sun_body_id != 0 && include_saturn && include_pan) {
        // Солнце добавляет общую гелиоцентрическую гравитацию для абсолютных координат
        const sim::Vec2 delta = sun_position_at(time) - position;
        const double distance_squared = std::max(
            delta.length_squared(),
            constants::solar_radius * constants::solar_radius
        );

        acceleration += delta.normalized()
            * (constants::gravitational_constant * constants::solar_mass / distance_squared);
    }

    if (include_saturn && gravity_sources[0].enabled) {
        // Добавляем вклад Сатурна
        const sim::Vec2 delta = saturn_position_at(time) - position;
        const double distance_squared = std::max(
            delta.length_squared(),
            constants::saturn_mean_radius * constants::saturn_mean_radius
        );

        acceleration += delta.normalized()
            * (constants::gravitational_constant * constants::saturn_mass / distance_squared);
    }

    if (include_pan && gravity_sources[1].enabled) {
        // Добавляем вклад Пана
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
    const StarSystem& active_system = active_star_system();

    if (active_system.name != "Solar System") {
        const auto star = std::find_if(
            active_system.celestial_bodies.begin(),
            active_system.celestial_bodies.end(),
            [](const CelestialBody& body) {
                return body.type == CelestialBodyType::Star;
            }
        );

        if (star == active_system.celestial_bodies.end()) {
            return {};
        }

        const sim::Vec2 relative_position = position - star->body.position;
        const double radius = relative_position.length();

        if (radius <= star->radius) {
            return {};
        }

        const double speed = std::sqrt(
            constants::gravitational_constant * star->mass / radius
        );

        return star->body.velocity + sim::perpendicular(relative_position).normalized() * speed;
    }

    // Считаем радиус относительно Сатурна
    const sim::Vec2 relative_position = position - saturn_position_at(simulation_time);
    const double radius = relative_position.length();

    if (radius <= constants::saturn_mean_radius) {
        return {};
    }

    const double speed = std::sqrt(
        constants::gravitational_constant * constants::saturn_mass / radius
    );

    // Добавляем касательную скорость к скорости Сатурна
    return saturn_velocity_at(simulation_time)
        + sim::perpendicular(relative_position).normalized() * speed;
}

// Вычисляет элементы орбиты
OrbitalElements Simulation::orbital_elements(const RigidBody2D& body) const {
    OrbitalElements result;
    const StarSystem& active_system = active_star_system();

    if (active_system.name != "Solar System") {
        const auto star = std::find_if(
            active_system.celestial_bodies.begin(),
            active_system.celestial_bodies.end(),
            [](const CelestialBody& celestial_body) {
                return celestial_body.type == CelestialBodyType::Star;
            }
        );

        if (star == active_system.celestial_bodies.end()) {
            return result;
        }

        const sim::Vec2 relative_position = body.position - star->body.position;
        const sim::Vec2 relative_velocity = body.velocity - star->body.velocity;
        const double radius = relative_position.length();
        const double gravitational_parameter = constants::gravitational_constant * star->mass;

        if (radius <= 1.0) {
            return result;
        }

        const double velocity_squared = relative_velocity.length_squared();
        const double angular_momentum = cross(relative_position, relative_velocity);

        result.specific_energy = 0.5 * velocity_squared - gravitational_parameter / radius;

        if (std::abs(result.specific_energy) > 1e-12) {
            result.semi_major_axis = -gravitational_parameter / (2.0 * result.specific_energy);
        }

        const double eccentricity_argument = 1.0
            + 2.0 * result.specific_energy * angular_momentum * angular_momentum
                / (gravitational_parameter * gravitational_parameter);
        result.eccentricity = std::sqrt(std::max(0.0, eccentricity_argument));
        return result;
    }

    // Переходим в систему отсчета Сатурна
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

    // Через энергию получаем размер орбиты
    result.specific_energy = 0.5 * velocity_squared - gravitational_parameter / radius;

    if (std::abs(result.specific_energy) > 1e-12) {
        result.semi_major_axis = -gravitational_parameter / (2.0 * result.specific_energy);
    }

    // Через момент импульса получаем форму орбиты
    const double eccentricity_squared = std::max(
        0.0,
        1.0
        + 2.0 * result.specific_energy * angular_momentum * angular_momentum
            / (gravitational_parameter * gravitational_parameter)
    );

    result.eccentricity = std::sqrt(eccentricity_squared);
    result.periapsis = result.semi_major_axis * (1.0 - result.eccentricity);
    result.apoapsis = result.semi_major_axis * (1.0 + result.eccentricity);

    // Считаем фазовую ошибку станции относительно Пана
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
        if (!asteroid.alive
            || (asteroid.current_system_id != 0
                && asteroid.current_system_id != active_star_system_id)) {
            continue;
        }

        // Сохраняем прошлое положение для непрерывных столкновений
        asteroid.previous_position = asteroid.body.position;

        if (asteroid.motion == AsteroidMotion::Static) {
            // Статический астероид движется по заданной окружности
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

        // Остальные астероиды интегрируются как свободные тела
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
