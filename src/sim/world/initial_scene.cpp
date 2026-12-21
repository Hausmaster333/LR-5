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

void Simulation::generate_asteroids_for_system(
    std::uint32_t system_id,
    const Vec2& anchor
) {
    const StarSystem* system = find_star_system(system_id);

    if (!system) {
        return;
    }

    const AsteroidFieldProfile& profile = system->asteroid_field;
    const OrbitalStation* station = find_station(asteroid_field_anchors.at(system_id));
    if (!station) throw std::logic_error("configured field anchor is missing");
    const double shield_clearance = station->shield_radius + 400.0;
    const double minimum_spawn_distance = std::max(
        profile.minimum_spawn_distance,
        shield_clearance
    );

    for (std::size_t index = 0; index < profile.target_population; index++) {
        const double share = (static_cast<double>(index) + 0.5)
            / static_cast<double>(profile.target_population);
        AsteroidMotion motion = AsteroidMotion::Gravitating;

        if (share < profile.static_share) {
            motion = AsteroidMotion::Static;
        } else if (share < profile.static_share + profile.inertial_share) {
            motion = AsteroidMotion::Inertial;
        }

        spawn_asteroid(
            system_id,
            motion,
            anchor,
            minimum_spawn_distance,
            profile.maximum_spawn_distance,
            random_generator
        );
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
    const StarSystem* system = find_star_system(system_id);

    if (!system) {
        return;
    }

    const AsteroidFieldProfile& profile = system->asteroid_field;
    Asteroid asteroid;

    // Случайно выбираем размер, плотность и внешний вид
    asteroid.id = next_id();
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
            station_list.begin(),
            station_list.end(),
            [&](const OrbitalStation& station) {
                return station.current_system_id == system_id
                    && (asteroid.body.position - station.structural_origin()).length()
                        <= station.shield_radius + asteroid.radius + 50.0;
            }
        );

        if (!inside_station_shield) {
            break;
        }
    }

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
    const CelestialBody* parent = dominant_celestial_body_at(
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
    asteroid_list.push_back(asteroid);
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
        replenish_asteroids(*station, *system, position->second);
    }
}

void Simulation::replenish_asteroids(const OrbitalStation& station, StarSystem& system,
                                    std::mt19937& rng) {
    const auto& profile = system.asteroid_field;
    const auto anchor = station.structural_origin();
    std::size_t local_count = 0;
    std::size_t system_count = 0;
    for (const auto& asteroid : asteroid_list) {
        if (asteroid.current_system_id != system.id) continue;
        ++system_count;
        if ((asteroid.body.position - anchor).length() <= profile.maximum_spawn_distance) ++local_count;
    }
    const auto required = profile.target_population > local_count ? profile.target_population - local_count : 0;
    const auto available = profile.maximum_population > system_count ? profile.maximum_population - system_count : 0;
    const auto count = std::min({profile.maximum_spawn_per_update, required, available});
    const auto minimum = std::max(profile.minimum_spawn_distance, station.shield_radius + 400.0);
    if (minimum > profile.maximum_spawn_distance) return;
    for (std::size_t i = 0; i < count; ++i) {
        const double selector = random_range(rng, 0.0, 1.0);
        const auto motion = selector < profile.static_share ? AsteroidMotion::Static
            : selector < profile.static_share + profile.inertial_share ? AsteroidMotion::Inertial
            : AsteroidMotion::Gravitating;
        spawn_asteroid(system.id, motion, anchor, minimum, profile.maximum_spawn_distance, rng);
    }
}

} // namespace sim
