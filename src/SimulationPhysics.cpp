#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

namespace {

// Проверяет, включен ли источник гравитации для Сатурна или Пана
// (для обычных тел всегда возвращает true)
bool gravity_source_enabled(
    const std::vector<GravitySource>& gravity_sources,
    std::uint32_t body_id,
    std::uint32_t saturn_body_id,
    std::uint32_t pan_body_id
) {
    if (body_id == saturn_body_id) {
        return gravity_sources.empty() || gravity_sources[0].enabled;
    }

    if (body_id == pan_body_id) {
        return gravity_sources.size() < 2 || gravity_sources[1].enabled;
    }

    return true;
}

} // namespace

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
    // Защита от обращения за границы массива, если источники еще не созданы
    if (gravity_sources.size() < 2) {
        return;
    }

    // Обновляем оба источника для текущего времени
    gravity_sources[0].previous_position = gravity_sources[0].position;
    gravity_sources[0].position = saturn_position_at(simulation_time);
    gravity_sources[0].velocity = saturn_velocity_at(simulation_time);

    gravity_sources[1].previous_position = gravity_sources[1].position;
    gravity_sources[1].position = pan_position_at(simulation_time);
    gravity_sources[1].velocity = pan_velocity_at(simulation_time);
}

sim::Vec2 Simulation::physical_celestial_position_at(
    std::uint32_t system_id,
    std::uint32_t body_id,
    double time
) const {
    if (system_id == solar_system_id && body_id == saturn_body_id) {
        return saturn_position_at(time);
    }

    if (system_id == solar_system_id && body_id == pan_body_id) {
        return pan_position_at(time);
    }

    const StarSystem* system = find_star_system(system_id);

    return system
        ? celestial_position_in_system_at(*system, body_id, time)
        : sim::Vec2{};
}

sim::Vec2 Simulation::physical_celestial_velocity_at(
    std::uint32_t system_id,
    std::uint32_t body_id,
    double time
) const {
    if (system_id == solar_system_id && body_id == saturn_body_id) {
        return saturn_velocity_at(time);
    }

    if (system_id == solar_system_id && body_id == pan_body_id) {
        return pan_velocity_at(time);
    }

    const StarSystem* system = find_star_system(system_id);

    return system
        ? celestial_velocity_in_system_at(*system, body_id, time)
        : sim::Vec2{};
}

sim::Vec2 Simulation::gravity_acceleration_from_body_at_time(
    std::uint32_t system_id,
    std::uint32_t body_id,
    const sim::Vec2& position,
    double time
) const {
    const StarSystem* system = find_star_system(system_id);

    if (!system) {
        return {};
    }

    const CelestialBody* body = find_celestial_body(*system, body_id);

    if (!body
        || body->type == CelestialBodyType::AsteroidBelt
        || body->mass <= 0.0) {
        return {};
    }

    // Пропускаем тела, чья гравитация отключена (Сатурн или Пан)
    if (!gravity_source_enabled(
            gravity_sources,
            body_id,
            saturn_body_id,
            pan_body_id)) {
        return {};
    }

    const sim::Vec2 delta = physical_celestial_position_at(
        system_id,
        body_id,
        time
    ) - position;
    const double distance_squared = std::max(
        delta.length_squared(),
        body->radius * body->radius
    );

    if (distance_squared <= 0.0 || delta.length_squared() <= 1e-18) {
        return {};
    }

    return delta.normalized()
        * (constants::gravitational_constant * body->mass / distance_squared);
}

sim::Vec2 Simulation::gravity_acceleration_for_system_at_time(
    std::uint32_t system_id,
    const sim::Vec2& position,
    double time
) const {
    const StarSystem* system = find_star_system(system_id);

    if (!system) {
        return {};
    }

    sim::Vec2 acceleration;

    for (const CelestialBody& body : system->celestial_bodies) {
        if (body.type == CelestialBodyType::AsteroidBelt || body.mass <= 0.0) {
            continue;
        }

        // Пропускаем тела, чья гравитация отключена (Сатурн или Пан)
        if (!gravity_source_enabled(
                gravity_sources,
                body.id,
                saturn_body_id,
                pan_body_id)) {
            continue;
        }

        const sim::Vec2 body_position = physical_celestial_position_at(
            system_id,
            body.id,
            time
        );

        const sim::Vec2 delta = body_position - position;
        const double delta_squared = delta.length_squared();

        if (delta_squared <= 1e-18) {
            continue;
        }

        const double distance_squared = std::max(
            delta_squared,
            body.radius * body.radius
        );

        acceleration += delta.normalized()
            * (constants::gravitational_constant * body.mass / distance_squared);
    }

    return acceleration;
}

const CelestialBody* Simulation::dominant_celestial_body_at(
    std::uint32_t system_id,
    const sim::Vec2& position,
    double time
) const {
    const StarSystem* system = find_star_system(system_id);

    if (!system) {
        return nullptr;
    }

    const CelestialBody* dominant = nullptr;
    double maximum_acceleration = 0.0;

    for (const CelestialBody& body : system->celestial_bodies) {
        if (body.type == CelestialBodyType::AsteroidBelt || body.mass <= 0.0) {
            continue;
        }

        // Пропускаем тела, чья гравитация отключена (Сатурн или Пан),
        // чтобы HUD и круговая орбита соответствовали интегратору
        if (!gravity_source_enabled(
                gravity_sources,
                body.id,
                saturn_body_id,
                pan_body_id)) {
            continue;
        }

        const sim::Vec2 body_position = physical_celestial_position_at(
            system_id,
            body.id,
            time
        );

        const sim::Vec2 relative = position - body_position;
        const double distance_squared = std::max(
            relative.length_squared(),
            body.radius * body.radius
        );
        const double acceleration = constants::gravitational_constant
            * body.mass / distance_squared;

        if (acceleration > maximum_acceleration) {
            dominant = &body;
            maximum_acceleration = acceleration;
        }
    }

    return dominant;
}

sim::Vec2 Simulation::gravity_acceleration_at_time(
    const sim::Vec2& position,
    double time,
    bool include_saturn,
    bool include_pan
) const {
    if (include_saturn && include_pan) {
        return gravity_acceleration_for_system_at_time(
            active_star_system_id,
            position,
            time
        );
    }

    if (active_star_system_id != solar_system_id) {
        return {};
    }

    sim::Vec2 acceleration;

    if (include_saturn) {
        acceleration += gravity_acceleration_from_body_at_time(
            solar_system_id,
            saturn_body_id,
            position,
            time
        );
    }

    if (include_pan) {
        acceleration += gravity_acceleration_from_body_at_time(
            solar_system_id,
            pan_body_id,
            position,
            time
        );
    }

    return acceleration;
}

// Возвращает текущее ускорение гравитации
sim::Vec2 Simulation::gravity_acceleration_at(
    const sim::Vec2& position,
    bool include_saturn,
    bool include_pan
) const {
    return gravity_acceleration_at_time(position, simulation_time, include_saturn, include_pan);
}

sim::Vec2 Simulation::circular_orbit_velocity_for_system_at(
    std::uint32_t system_id,
    const sim::Vec2& position
) const {
    const CelestialBody* primary = dominant_celestial_body_at(
        system_id,
        position,
        simulation_time
    );

    if (!primary) {
        return {};
    }

    const sim::Vec2 primary_position = physical_celestial_position_at(
        system_id,
        primary->id,
        simulation_time
    );
    const sim::Vec2 relative_position = position - primary_position;
    const double radius = relative_position.length();

    if (radius <= primary->radius) {
        return {};
    }

    const double speed = std::sqrt(
        constants::gravitational_constant * primary->mass / radius
    );

    return physical_celestial_velocity_at(
        system_id,
        primary->id,
        simulation_time
    )
        + sim::perpendicular(relative_position).normalized() * speed;
}

// Возвращает скорость круговой орбиты
sim::Vec2 Simulation::circular_orbit_velocity_at(const sim::Vec2& position) const {
    return circular_orbit_velocity_for_system_at(active_star_system_id, position);
}

sim::Vec2 Simulation::circular_orbit_velocity_at(
    std::uint32_t system_id,
    const sim::Vec2& position
) const {
    return circular_orbit_velocity_for_system_at(system_id, position);
}

// Вычисляет элементы орбиты
OrbitalElements Simulation::orbital_elements_for_system(
    const RigidBody2D& body,
    std::uint32_t system_id
) const {
    OrbitalElements result;
    const CelestialBody* primary = dominant_celestial_body_at(
        system_id,
        body.position,
        simulation_time
    );

    if (!primary) {
        return result;
    }

    return orbital_elements_relative_to(body, system_id, primary->id);
}

// Вычисляет элементы орбиты относительно явно заданного тела
OrbitalElements Simulation::orbital_elements_relative_to(
    const RigidBody2D& body,
    std::uint32_t system_id,
    std::uint32_t parent_body_id
) const {
    OrbitalElements result;
    const StarSystem* system = find_star_system(system_id);
    const CelestialBody* primary = system
        ? find_celestial_body(*system, parent_body_id)
        : nullptr;

    if (!primary) {
        return result;
    }

    const sim::Vec2 relative_position = body.position
        - physical_celestial_position_at(system_id, primary->id, simulation_time);
    const sim::Vec2 relative_velocity = body.velocity
        - physical_celestial_velocity_at(system_id, primary->id, simulation_time);
    const double radius = relative_position.length();
    const double gravitational_parameter = constants::gravitational_constant
        * primary->mass;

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

    return result;
}

// Вычисляет элементы орбиты в активной системе
OrbitalElements Simulation::orbital_elements(const RigidBody2D& body) const {
    return orbital_elements_for_system(body, active_star_system_id);
}

// Обновляет движение астероидов
void Simulation::update_asteroids(double time_step) {
    for (Asteroid& asteroid : asteroid_list) {
        if (!asteroid.alive) {
            continue;
        }

        // Сохраняем прошлое положение для непрерывных столкновений
        asteroid.previous_position = asteroid.body.position;

        if (asteroid.motion == AsteroidMotion::Static) {
            const StarSystem* system = find_star_system(asteroid.current_system_id);
            const CelestialBody* parent = system
                ? find_celestial_body(*system, asteroid.orbit_parent_body_id)
                : nullptr;

            if (!parent) {
                asteroid.motion = AsteroidMotion::Gravitating;
            } else {
                // Кинематический астероид обращается вокруг своего локального тела
                const double radius = asteroid.orbital_anchor.length();
                const double angular_velocity = std::sqrt(
                    constants::gravitational_constant * parent->mass
                    / std::pow(radius, 3.0)
                );
                const double angle = angular_velocity
                    * (simulation_time + time_step - asteroid.anchor_time);
                const sim::Vec2 relative_position = sim::rotated(
                    asteroid.orbital_anchor,
                    angle
                );
                asteroid.body.position = physical_celestial_position_at(
                    asteroid.current_system_id,
                    parent->id,
                    simulation_time + time_step
                ) + relative_position;
                asteroid.body.velocity = physical_celestial_velocity_at(
                    asteroid.current_system_id,
                    parent->id,
                    simulation_time + time_step
                ) + sim::perpendicular(relative_position) * angular_velocity;
                asteroid.body.angle = sim::normalize_angle(
                    asteroid.body.angle + asteroid.body.angular_velocity * time_step
                );
                continue;
            }
        }

        // Остальные астероиды интегрируются как свободные тела
        const bool use_gravity = asteroid.motion == AsteroidMotion::Gravitating;
        const sim::Vec2 gravity_before = use_gravity
            ? gravity_acceleration_for_system_at_time(
                asteroid.current_system_id,
                asteroid.body.position,
                simulation_time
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
                simulation_time + time_step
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
sim::Vec2 Simulation::station_point_velocity(
    const OrbitalStation& station,
    const sim::Vec2& world_point
) const {
    return point_velocity(station.body, world_point);
}

} // namespace sim
