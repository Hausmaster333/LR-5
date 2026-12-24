#include "sim/simulation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace sim {

// Возвращает случайное число из диапазона
static double random_range(std::mt19937& random, double minimum, double maximum) {
    return std::uniform_real_distribution<double>(minimum, maximum)(random);
}

void Simulation::validate_field_profile(const OrbitalStationRead& station, const WorldSystem& system) const {
    const auto& field = system.asteroid_field;
    const auto range = [](double minimum, double maximum, bool strictly_positive) {
        return std::isfinite(minimum) && std::isfinite(maximum) && maximum >= minimum &&
            (strictly_positive ? minimum > 0.0 : minimum >= 0.0);
    };
    const auto fraction = [](double value) { return std::isfinite(value) && value >= 0.0 && value <= 1.0; };
    const auto existing = std::ranges::count_if(std::as_const(asteroid_list), [&](const AsteroidRead& asteroid) {
        return asteroid.alive && asteroid.current_system_id == system.id;
    });
    if (field.target_population > field.maximum_population ||
        static_cast<std::size_t>(existing) > field.maximum_population ||
        !range(field.minimum_radius, field.maximum_radius, true) ||
        !range(field.minimum_density, field.maximum_density, true) ||
        !range(field.minimum_added_speed, field.maximum_added_speed, false) ||
        !range(field.minimum_spawn_distance, field.maximum_spawn_distance, true) ||
        !fraction(field.static_share) || !fraction(field.inertial_share) || !fraction(field.gravitating_share) ||
        std::abs(field.static_share + field.inertial_share + field.gravitating_share - 1.0) > 1e-12 ||
        !std::isfinite(field.maintenance_interval) || field.maintenance_interval <= 0.0 ||
        !std::isfinite(field.cleanup_distance) || field.cleanup_distance < field.maximum_spawn_distance ||
        !std::isfinite(field.maximum_visible_radius) || field.maximum_visible_radius < 0.0) {
        throw std::invalid_argument("world: system " + std::to_string(system.id) + " invalid asteroid field profile");
    }
    if (field.target_population != 0 &&
        (field.maximum_spawn_distance < station.shield_radius + 400.0 ||
         field.maximum_spawn_distance <= station.shield_radius + field.minimum_radius + 50.0)) {
        throw std::invalid_argument("world: system " + std::to_string(system.id) + " asteroid field entirely inside shield clearance");
    }
}

// Создает случайный астероид
void Simulation::spawn_asteroid(
    std::uint32_t system_id,
    AsteroidMotion motion,
    const sim::Vec2& anchor,
    double minimum_distance,
    double maximum_distance,
    std::mt19937& rng
) {
    const WorldSystem* system = find_star_system(system_id);

    if (!system) {
        return;
    }

    const AsteroidFieldProfile& profile = system->asteroid_field;
    if (!has_entity_ids(next_entity_id)) return;
    Asteroid asteroid;

    // Случайно выбираем размер, плотность и внешний вид
    asteroid.id = next_entity_id;
    asteroid.current_system_id = system_id;
    asteroid.motion = motion;
    asteroid.radius = random_range(
        rng,
        profile.minimum_radius,
        profile.maximum_radius
    );
    asteroid.density = random_range(
        rng,
        profile.minimum_density,
        profile.maximum_density
    );
    asteroid.geometry_seed = rng();

    // Ищем свободную точку вне щита станции
    bool accepted_position = false;
    for (int attempt = 0; attempt < 32; attempt++) {
        const double angle = random_range(rng, 0.0, 2.0 * constants::pi);
        const double distance = random_range(
            rng,
            minimum_distance,
            maximum_distance
        );

        asteroid.body.position = anchor
            + sim::Vec2{std::cos(angle), std::sin(angle)} * distance;

        const bool inside_station_shield = std::any_of(
            std::as_const(station_list).begin(),
            std::as_const(station_list).end(),
            [&](const OrbitalStationRead& station) {
                return station.current_system_id == system_id
                    && (asteroid.body.position - station.structural_origin()).length()
                        <= station.shield_radius + asteroid.radius + 50.0;
            }
        );

        if (!inside_station_shield) {
            accepted_position = true;
            break;
        }
    }

    if (!accepted_position) return;

    // Массу и инерцию получаем из объема каменной глыбы
    const double volume = 4.0 / 3.0 * constants::pi
        * asteroid.radius * asteroid.radius * asteroid.radius;

    asteroid.body.mass = volume * asteroid.density;
    asteroid.body.inertia = 0.4 * asteroid.body.mass
        * asteroid.radius * asteroid.radius;
    asteroid.body.angle = random_range(
        rng,
        -constants::pi,
        constants::pi
    );
    asteroid.body.angular_velocity = random_range(rng, -0.25, 0.25);
    // Основой служит локальная круговая орбитальная скорость
    const CelestialRead* parent = dominant_celestial_body_at(
        asteroid.current_system_id,
        asteroid.body.position,
        clock.time()
    );

    if (parent) {
        asteroid.orbit_parent_body_id = parent->id;
        asteroid.orbital_anchor = asteroid.body.position
            - physical_celestial_position_at(
                asteroid.current_system_id,
                parent->id,
                clock.time()
            );
    }

    asteroid.body.velocity = circular_orbit_velocity_for_system_at(
        asteroid.current_system_id,
        asteroid.body.position
    );

    if (motion != AsteroidMotion::Static) {
        // Подвижным астероидам добавляем случайную относительную скорость
        const double velocity_angle = random_range(
            rng,
            0.0,
            2.0 * constants::pi
        );

        asteroid.body.velocity += sim::Vec2{
            std::cos(velocity_angle),
            std::sin(velocity_angle)
        } * random_range(
            rng,
            profile.minimum_added_speed,
            profile.maximum_added_speed
        );
    }

    asteroid.previous_position = asteroid.body.position;
    asteroid.anchor_time = clock.time();
    if (motion == AsteroidMotion::Static) {
        auto validation_sample = asteroid;
        if (!sample_static_asteroid(validation_sample, clock.time())) return;
    }
    if (!std::isfinite(asteroid.body.mass) || !std::isfinite(asteroid.body.inertia) ||
        !std::isfinite(asteroid.body.velocity.x) || !std::isfinite(asteroid.body.velocity.y)) return;
    asteroid_list.insert(world_entities(), asteroid);
    static_cast<void>(claim_entity_id(next_entity_id));
}

// Поле принадлежит системе, а не кадру. Существующие физические ID сохраняются.
void Simulation::maintain_station_asteroid_fields() {
    for (const auto& [system_id, station_id] : asteroid_field_anchors) {
        const auto* station = find_station(station_id);
        if (!station) continue;
        auto* system = find_star_system_mutable(system_id);
        if (!system) continue;
        const double next = system->last_asteroid_maintenance_time
            + system->asteroid_field.maintenance_interval;
        if (clock.time() < next) continue;
        system->last_asteroid_maintenance_time = clock.time();
        const std::uint32_t version = 1;
        std::seed_seq seed{seed_value, system->id, version};
        auto position = asteroid_streams.find(system->id);
        if (position == asteroid_streams.end()) {
            position = asteroid_streams.try_emplace(system->id, seed).first;
        }
        replenish_asteroids(*station, *system, position->second, false);
    }
}

void Simulation::replenish_asteroids(const OrbitalStationRead& station, const WorldSystem& system,
                                    std::mt19937& rng, bool initial) {
    const auto& profile = system.asteroid_field;
    const auto anchor = station.structural_origin();
    std::size_t local_count = 0;
    std::size_t system_count = 0;
    for (const auto& asteroid : asteroid_list) {
        if (!asteroid.alive || asteroid.current_system_id != system.id) continue;
        ++system_count;
        if ((asteroid.body.position - anchor).length() <= profile.maximum_spawn_distance) ++local_count;
    }
    const auto required = profile.target_population > local_count ? profile.target_population - local_count : 0;
    const auto available = profile.maximum_population > system_count ? profile.maximum_population - system_count : 0;
    const auto count = std::min({initial ? required : profile.maximum_spawn_per_update, required, available});
    const auto minimum = std::max(profile.minimum_spawn_distance, station.shield_radius + 400.0);
    if (minimum > profile.maximum_spawn_distance) return;
    for (std::size_t i = 0; i < count && has_entity_ids(next_entity_id); ++i) {
        const double selector = initial ? (static_cast<double>(i) + 0.5) / static_cast<double>(count)
                                        : random_range(rng, 0.0, 1.0);
        const auto motion = selector < profile.static_share ? AsteroidMotion::Static
            : selector < profile.static_share + profile.inertial_share ? AsteroidMotion::Inertial
            : AsteroidMotion::Gravitating;
        spawn_asteroid(system.id, motion, anchor, minimum, profile.maximum_spawn_distance, rng);
    }
}

} // namespace sim
