#include "gravity_frame.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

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

// Возвращает расход топлива ракеты
double Missile::mass_flow_at_full_thrust() const {
    if (specific_impulse <= 0.0) {
        return 0.0;
    }

    return maximum_thrust / (specific_impulse * constants::standard_gravity);
}

namespace {

// Для центра пары берём невозмущённую орбиту. Вызов физической выборки
// здесь снова привёл бы к расчёту той же пары.
BodyOrbitSample orbital_origin(const WorldSystem& system, const CelestialRead& body, double time) {
    const auto* parent = body.parent_body_id ? find_celestial_body(system, *body.parent_body_id) : nullptr;
    if (!parent) return {body.id, {}, {}};
    const auto base = orbital_origin(system, *parent, time);
    return {body.id, base.position + OrbitalMotionSystem::orbit_position(body.orbit, parent->mass, time),
        base.velocity + OrbitalMotionSystem::orbit_velocity(body.orbit, parent->mass, time)};
}

} // namespace

BodyOrbitSample Simulation::sample_pair_body(std::uint32_t body_id, double time) const {
    const auto& pair = *circular_pair;
    const auto* system = find_star_system(pair.system);
    const auto* primary = find_celestial_body(*system, pair.primary);
    const auto* secondary = find_celestial_body(*system, pair.secondary);
    const auto origin = orbital_origin(*system, *primary, time);
    const double mass = body_id == pair.primary ? secondary->mass : primary->mass;
    const double radius = pair.separation * mass / (primary->mass + secondary->mass);
    const double sign = body_id == pair.primary ? -1.0 : 1.0;
    const double angle = pair_angular_velocity * (time - pair.epoch) + pair.phase;
    const Vec2 offset{sign * radius * std::cos(angle), sign * radius * std::sin(angle)};
    return {body_id, origin.position + offset, origin.velocity + perpendicular(offset) * pair_angular_velocity};
}

std::optional<GravitySource> Simulation::gravity_source(std::uint32_t system_id, std::uint32_t body_id) const {
    const auto* system = find_star_system(system_id);
    const auto* body = system ? find_celestial_body(*system, body_id) : nullptr;
    if (!body) return std::nullopt;
    const auto* label = &body->name;
    if (circular_pair && circular_pair->system == system_id) {
        if (body_id == circular_pair->primary && !circular_pair->primary_label.empty())
            label = &circular_pair->primary_label;
        if (body_id == circular_pair->secondary && !circular_pair->secondary_label.empty())
            label = &circular_pair->secondary_label;
    }
    return GravitySource{*label, body->body.position, body->body.velocity, body->previous_position,
        body->mass, body->radius, !disabled_gravity_sources.contains(body_id), body_id};
}

Vec2 Simulation::physical_celestial_position_at(std::uint32_t system_id, std::uint32_t body_id, double time) const {
    if (circular_pair && circular_pair->system == system_id &&
        (circular_pair->primary == body_id || circular_pair->secondary == body_id))
        return sample_pair_body(body_id, time).position;
    const auto* system = find_star_system(system_id);
    const auto* body = system ? find_celestial_body(*system, body_id) : nullptr;
    if (!body || !body->parent_body_id) return {};
    const auto* parent = find_celestial_body(*system, *body->parent_body_id);
    if (!parent) return {};
    return physical_celestial_position_at(system_id, parent->id, time)
        + OrbitalMotionSystem::orbit_position(body->orbit, parent->mass, time);
}

Vec2 Simulation::physical_celestial_velocity_at(std::uint32_t system_id, std::uint32_t body_id, double time) const {
    if (circular_pair && circular_pair->system == system_id &&
        (circular_pair->primary == body_id || circular_pair->secondary == body_id))
        return sample_pair_body(body_id, time).velocity;
    const auto* system = find_star_system(system_id);
    const auto* body = system ? find_celestial_body(*system, body_id) : nullptr;
    if (!body || !body->parent_body_id) return {};
    const auto* parent = find_celestial_body(*system, *body->parent_body_id);
    if (!parent) return {};
    return physical_celestial_velocity_at(system_id, parent->id, time)
        + OrbitalMotionSystem::orbit_velocity(body->orbit, parent->mass, time);
}

sim::Vec2 Simulation::gravity_acceleration_from_body_at_time(
    std::uint32_t system_id,
    std::uint32_t body_id,
    const sim::Vec2& position,
    double time
) const {
    const WorldSystem* system = find_star_system(system_id);

    if (!system) {
        return {};
    }

    const CelestialRead* body = find_celestial_body(*system, body_id);

    if (!body
        || body->type == CelestialBodyType::AsteroidBelt
        || body->mass <= 0.0) {
        return {};
    }

    // Пропускаем тела, чья гравитация отключена
    if (disabled_gravity_sources.contains(body_id)) {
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

const std::vector<Vec2>& Simulation::predicted_positions(const WorldSystem& system, double time) const {
    auto& next = world_lookup.predicted[system.id];
    if (next.time != time || next.positions.size() != system.celestial_bodies.size()) {
        next.positions.clear();
        next.positions.reserve(system.celestial_bodies.size());
        for (const auto& body : system.celestial_bodies)
            next.positions.push_back(physical_celestial_position_at(system.id, body.id, time));
        next.time = time;
    }
    return next.positions;
}

sim::Vec2 Simulation::gravity_acceleration_for_system_at_time(
    std::uint32_t system_id,
    const sim::Vec2& position,
    double time
) const {
    const WorldSystem* system = find_star_system(system_id);

    if (!system) {
        return {};
    }

    // Все интеграторы в системе используют одинаковые положения источников в момент t.
    const std::vector<Vec2>* positions = nullptr;
    if (time != orbits.published_time()) positions = &predicted_positions(*system, time);
    sim::Vec2 acceleration;
    std::size_t index = 0;
    for (const CelestialRead& body : system->celestial_bodies) {
        const auto body_position = positions ? (*positions)[index] : body.body.position;
        ++index;
        if (body.type == CelestialBodyType::AsteroidBelt || body.mass <= 0.0 ||
            disabled_gravity_sources.contains(body.id)) continue;

        acceleration += GravityFrame::contribution(body_position - position,
            constants::gravitational_constant * body.mass, body.radius * body.radius);
    }

    return acceleration;
}

const CelestialRead* Simulation::dominant_celestial_body_at(
    std::uint32_t system_id,
    const sim::Vec2& position,
    double time
) const {
    const WorldSystem* system = find_star_system(system_id);

    if (!system) {
        return nullptr;
    }

    const CelestialRead* dominant = nullptr;
    double maximum_acceleration = 0.0;

    for (const CelestialRead& body : system->celestial_bodies) {
        if (body.type == CelestialBodyType::AsteroidBelt || body.mass <= 0.0) {
            continue;
        }

        // Пропускаем тела, чья гравитация отключена,
        // чтобы HUD и круговая орбита соответствовали интегратору
        if (disabled_gravity_sources.contains(body.id)) {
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

Vec2 Simulation::gravity_acceleration_at(const Vec2& position) const {
    return gravity_acceleration_for_system_at_time(active_star_system_id, position, clock.time());
}

std::optional<Vec2> Simulation::gravity_contribution_at(std::uint32_t system, std::uint32_t source,
    const Vec2& position) const {
    const auto* region = find_star_system(system);
    if (!region || std::ranges::none_of(region->celestial_bodies,
            [source](const CelestialRead& body) { return body.id == source; })) {
        return std::nullopt;
    }
    return gravity_acceleration_from_body_at_time(system, source, position, clock.time());
}

sim::Vec2 Simulation::circular_orbit_velocity_for_system_at(
    std::uint32_t system_id,
    const sim::Vec2& position
) const {
    const CelestialRead* primary = dominant_celestial_body_at(
        system_id,
        position,
        clock.time()
    );

    if (!primary) {
        return {};
    }

    const sim::Vec2 primary_position = physical_celestial_position_at(
        system_id,
        primary->id,
        clock.time()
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
        clock.time()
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
    const CelestialRead* primary = dominant_celestial_body_at(
        system_id,
        body.position,
        clock.time()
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
    const WorldSystem* system = find_star_system(system_id);
    const CelestialRead* primary = system
        ? find_celestial_body(*system, parent_body_id)
        : nullptr;

    if (!primary) {
        return result;
    }

    const sim::Vec2 relative_position = body.position
        - physical_celestial_position_at(system_id, primary->id, clock.time());
    const sim::Vec2 relative_velocity = body.velocity
        - physical_celestial_velocity_at(system_id, primary->id, clock.time());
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
// Возвращает скорость мировой точки тела
sim::Vec2 Simulation::point_velocity(
    const RigidBody2D& body,
    const sim::Vec2& world_point
) const {
    return body.velocity
        + sim::perpendicular(world_point - body.position) * body.angular_velocity;
}

} // namespace sim
