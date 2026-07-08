#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace sim {

// Ищет ближайшую точку отрезка к центру
static sim::Vec2 closest_relative_segment_point(const sim::Vec2& start, const sim::Vec2& end) {
    const sim::Vec2 segment = end - start;
    const double segment_length_squared = segment.length_squared();

    if (segment_length_squared <= 1e-12) {
        return start;
    }

    const double parameter = clamp(
        -dot(start, segment) / segment_length_squared,
        0.0,
        1.0
    );

    return start + segment * parameter;
}

// Ищет первый вход отрезка в окружность
static std::optional<double> segment_circle_entry(
    const sim::Vec2& start,
    const sim::Vec2& end,
    double radius
) {
    if (start.length_squared() <= radius * radius) {
        return 0.0;
    }

    const sim::Vec2 delta = end - start;
    const double a = delta.length_squared();

    if (a <= 1e-12) {
        return std::nullopt;
    }

    const double b = 2.0 * dot(start, delta);
    const double c = start.length_squared() - radius * radius;
    const double discriminant = b * b - 4.0 * a * c;

    if (discriminant < 0.0) {
        return std::nullopt;
    }

    const double root = std::sqrt(discriminant);
    const double first = (-b - root) / (2.0 * a);
    const double second = (-b + root) / (2.0 * a);

    if (first >= 0.0 && first <= 1.0) {
        return first;
    }

    if (second >= 0.0 && second <= 1.0) {
        return second;
    }

    return std::nullopt;
}
// Проверяет непрерывное пересечение кругов
bool swept_relative_circle_hit(
    const sim::Vec2& relative_start,
    const sim::Vec2& relative_end,
    double combined_radius
) {
    return closest_relative_segment_point(relative_start, relative_end).length_squared() <= combined_radius * combined_radius;
}

// Обрабатывает попадания и столкновения
void Simulation::resolve_collisions() {
    // Сначала проверяем попадания ракет по астероидам
    for (Missile& missile : missile_list) {
        if (!missile.alive || missile.current_system_id != active_star_system_id) {
            continue;
        }

        for (Asteroid& asteroid : asteroid_list) {
            if (!asteroid.alive
                || (asteroid.current_system_id != 0
                    && asteroid.current_system_id != missile.current_system_id)) {
                continue;
            }

            // Проверяем весь путь ракеты за физический шаг
            const bool hit = swept_relative_circle_hit(
                missile.previous_position - asteroid.previous_position,
                missile.body.position - asteroid.body.position,
                missile.collision_radius + asteroid.radius + 5.0
            );

            if (!hit) {
                continue;
            }

            // Удаляем оба объекта и создаем событие взрыва
            missile.alive = false;
            asteroid.alive = false;
            push_event(
                SimulationEventType::AsteroidDestroyed,
                asteroid.body.position,
                asteroid.body.velocity,
                asteroid.id
            );
            score_value += 100;
            break;
        }
    }

    // Затем проверяем снаряды рельсотрона
    for (Projectile& projectile : projectile_list) {
        if (!projectile.alive || projectile.current_system_id != active_star_system_id) {
            continue;
        }

        for (Asteroid& asteroid : asteroid_list) {
            if (!asteroid.alive
                || (asteroid.current_system_id != 0
                    && asteroid.current_system_id != projectile.current_system_id)) {
                continue;
            }

            const bool hit = swept_relative_circle_hit(
                projectile.previous_position - asteroid.previous_position,
                projectile.body.position - asteroid.body.position,
                projectile.radius + asteroid.radius
            );

            if (!hit) {
                continue;
            }

            projectile.alive = false;
            asteroid.alive = false;
            push_event(
                SimulationEventType::AsteroidDestroyed,
                asteroid.body.position,
                asteroid.body.velocity,
                asteroid.id
            );
            score_value += 100;
            break;
        }
    }

    // После оружия обрабатываем контакты крупных объектов
    resolve_projectile_spacecraft_collisions();
    resolve_spacecraft_asteroid_collisions();
    resolve_spacecraft_station_collisions();
}

// Проверяет попадания снарядов в корабли
void Simulation::resolve_projectile_spacecraft_collisions() {
    // Каждый снаряд проверяется против чужих кораблей
    for (Projectile& projectile : projectile_list) {
        if (!projectile.alive || projectile.current_system_id != active_star_system_id) {
            continue;
        }

        for (Spacecraft& ship : spacecraft_list) {
            if (!ship.alive()
                || ship.current_system_id != projectile.current_system_id
                || ship.id == projectile.owner_ship_id) {
                continue;
            }

            bool collision = false;

            // Проверяем все круги составного корпуса
            for (const CircleCollider& collider : ship.colliders) {
                const sim::Vec2 current_center = ship.body.position
                    + sim::rotated(collider.local_center, ship.body.angle);
                const sim::Vec2 previous_center = ship.previous_position
                    + sim::rotated(collider.local_center, ship.body.angle);

                collision = swept_relative_circle_hit(
                    projectile.previous_position - previous_center,
                    projectile.body.position - current_center,
                    projectile.radius + collider.radius
                );

                if (collision) {
                    break;
                }
            }

            if (!collision) {
                continue;
            }

            projectile.alive = false;

            // Переводим кинетическую энергию в урон
            const double impact_energy = 0.5 * projectile.body.mass
                * (projectile.body.velocity - ship.body.velocity).length_squared();
            damage_spacecraft(
                ship,
                impact_energy / ship.impact_energy_per_hit_point,
                projectile.body.position
            );
            break;
        }
    }
}

// Передает импульс кораблю и астероиду
void Simulation::resolve_spacecraft_asteroid_collisions() {
    // Проверяем астероиды против свободных кораблей
    for (Asteroid& asteroid : asteroid_list) {
        if (!asteroid.alive
            || (asteroid.current_system_id != 0
                && asteroid.current_system_id != active_star_system_id)) {
            continue;
        }

        for (Spacecraft& ship : spacecraft_list) {
            if (!ship.alive()
                || (asteroid.current_system_id != 0
                    && ship.current_system_id != asteroid.current_system_id)
                || ship.docked()) {
                continue;
            }

            // Быстро отбрасываем заведомо далекие пары
            if ((ship.body.position - asteroid.body.position).length()
                > ship.bounding_radius + asteroid.radius + 100.0) {
                continue;
            }

            const CircleCollider* contact_collider = nullptr;
            sim::Vec2 collider_center;
            sim::Vec2 contact_offset;
            double best_separation = std::numeric_limits<double>::max();

            // Ищем круг корпуса с самым глубоким контактом
            for (const CircleCollider& collider : ship.colliders) {
                const sim::Vec2 current_center = ship.body.position
                    + sim::rotated(collider.local_center, ship.body.angle);
                const sim::Vec2 previous_center = ship.previous_position
                    + sim::rotated(collider.local_center, ship.body.angle);
                const sim::Vec2 relative_start = previous_center
                    - asteroid.previous_position;
                const sim::Vec2 relative_end = current_center - asteroid.body.position;
                const double combined_radius = collider.radius + asteroid.radius;
                const sim::Vec2 closest_offset = closest_relative_segment_point(
                    relative_start,
                    relative_end
                );
                const double separation = closest_offset.length() - combined_radius;

                if (separation <= 0.0 && separation < best_separation) {
                    contact_collider = &collider;
                    collider_center = current_center;
                    contact_offset = closest_offset;
                    best_separation = separation;
                }
            }

            if (!contact_collider) {
                continue;
            }

            // Строим нормаль от астероида к кораблю
            const sim::Vec2 current_offset = collider_center - asteroid.body.position;
            const double combined_radius = contact_collider->radius
                + asteroid.radius;
            sim::Vec2 normal = current_offset.length_squared()
                <= combined_radius * combined_radius
                ? current_offset
                : contact_offset;

            if (normal.length_squared() <= 1e-12) {
                normal = current_offset.length_squared() > 1e-12
                    ? current_offset
                    : ship.body.position - asteroid.body.position;
            }

            normal = normal.length_squared() > 1e-12
                ? normal.normalized()
                : sim::Vec2{1.0, 0.0};

            // Считаем скорость именно в точке удара
            const sim::Vec2 contact_point = asteroid.body.position
                + normal * asteroid.radius;
            const sim::Vec2 relative_velocity = point_velocity(ship.body, contact_point)
                - point_velocity(asteroid.body, contact_point);
            const double closing_speed = -dot(relative_velocity, normal);

            if (closing_speed > 0.0) {
                // После удара статический астероид становится гравитирующим
                if (asteroid.motion == AsteroidMotion::Static) {
                    asteroid.motion = AsteroidMotion::Gravitating;
                }

                // Учитываем массы и плечи относительно центров масс
                const sim::Vec2 ship_arm = contact_point - ship.body.position;
                const sim::Vec2 asteroid_arm = contact_point - asteroid.body.position;
                const double ship_normal_arm = cross(ship_arm, normal);
                const double asteroid_normal_arm = cross(asteroid_arm, normal);
                const double effective_inverse_mass = 1.0 / ship.body.mass
                    + 1.0 / asteroid.body.mass
                    + ship_normal_arm * ship_normal_arm / ship.body.inertia
                    + asteroid_normal_arm * asteroid_normal_arm / asteroid.body.inertia;
                const double impulse_magnitude = 1.20 * closing_speed
                    / effective_inverse_mass;
                const sim::Vec2 impulse = normal * impulse_magnitude;

                // Передаем телам равные противоположные импульсы
                ship.body.apply_impulse_at_point(impulse, contact_point);
                asteroid.body.apply_impulse_at_point(-impulse, contact_point);

                // Урон имеет задержку, а контакт обрабатывается каждый шаг
                if (simulation_time - asteroid.last_ship_hit_time >= 0.4) {
                    const double effective_mass = 1.0 / effective_inverse_mass;
                    const double impact_energy = 0.5 * effective_mass
                        * closing_speed * closing_speed;

                    damage_spacecraft(
                        ship,
                        impact_energy / ship.impact_energy_per_hit_point,
                        contact_point
                    );
                    asteroid.last_ship_hit_time = simulation_time;
                }
            }

            // Раздвигаем тела только на глубину контакта
            const double current_distance = current_offset.length();
            const double penetration = contact_collider->radius
                + asteroid.radius - current_distance;

            if (penetration > 0.0) {
                const double ship_inverse_mass = 1.0 / ship.body.mass;
                const double asteroid_inverse_mass = asteroid.motion
                    == AsteroidMotion::Static ? 0.0 : 1.0 / asteroid.body.mass;
                const double inverse_mass_sum = ship_inverse_mass
                    + asteroid_inverse_mass;
                const sim::Vec2 correction = normal * ((penetration + 0.01)
                    / inverse_mass_sum);

                ship.body.position += correction * ship_inverse_mass;
                asteroid.body.position -= correction * asteroid_inverse_mass;
            }
        }
    }
}
// Обрабатывает столкновения кораблей со станцией
void Simulation::resolve_spacecraft_station_collisions() {
    if (station_state.current_system_id != active_star_system_id) {
        return;
    }

    // Пристыкованные корабли уже входят в состав станции
    for (Spacecraft& ship : spacecraft_list) {
        if (!ship.alive()
            || ship.current_system_id != station_state.current_system_id
            || ship.docked()) {
            continue;
        }

        for (const CircleCollider& ship_collider : ship.colliders) {
            const sim::Vec2 ship_center = ship.body.position
                + sim::rotated(ship_collider.local_center, ship.body.angle);

            // В доковом коридоре воротник не мешает кораблю
            if (collider_in_docking_corridor(ship, ship_collider, ship_center)) {
                continue;
            }

            // Ищем пересечение с каждым кругом конструкции
            for (const StationCollider& station_collider : station_state.colliders) {
                const sim::Vec2 station_center = station_state.world_point(
                    station_collider.local_center
                );
                sim::Vec2 offset = ship_center - station_center;
                const double minimum_distance = ship_collider.radius
                    + station_collider.radius;

                if (offset.length_squared() >= minimum_distance * minimum_distance) {
                    continue;
                }

                // Строим нормаль и скорость поверхности станции
                const sim::Vec2 normal = offset.length_squared() > 1e-12
                    ? offset.normalized()
                    : sim::Vec2{1.0, 0.0};
                const sim::Vec2 contact_point = station_center
                    + normal * station_collider.radius;
                const sim::Vec2 station_velocity = station_point_velocity(contact_point);
                const sim::Vec2 relative_velocity = ship.body.velocity - station_velocity;
                const double inward_speed = dot(relative_velocity, normal);

                // Импульс нужен только при движении внутрь станции
                if (inward_speed < 0.0) {
                    const double inverse_mass = 1.0 / ship.body.mass
                        + 1.0 / station_state.body.mass;
                    const double impulse_magnitude = -1.1 * inward_speed / inverse_mass;
                    const sim::Vec2 impulse = normal * impulse_magnitude;

                    ship.body.velocity += impulse / ship.body.mass;
                    station_state.body.velocity -= impulse / station_state.body.mass;

                    const double reduced_mass = 1.0 / inverse_mass;
                    const double impact_energy = 0.5 * reduced_mass
                        * inward_speed * inward_speed;
                    damage_spacecraft(
                        ship,
                        impact_energy / ship.impact_energy_per_hit_point,
                        contact_point
                    );
                }

                // Выводим корабль из корпуса станции
                ship.body.position += normal * (
                    minimum_distance - std::sqrt(offset.length_squared()) + 0.1
                );
                break;
            }
        }
    }
}

// Обрабатывает щит и корпус станции
void Simulation::resolve_station_collisions() {
    if (station_state.current_system_id != active_star_system_id) {
        return;
    }

    // Сначала работает щит, затем твердая конструкция
    resolve_shield_boundary_collisions();
    resolve_station_structure_collisions();
}

// Отражает астероиды от границы щита
void Simulation::resolve_shield_boundary_collisions() {
    const sim::Vec2 shield_center = station_state.structural_origin();
    const sim::Vec2 previous_shield_center = station_state.previous_position
        - sim::rotated(station_state.center_of_mass_offset, station_state.body.angle);

    // Проверяем путь каждого движущегося астероида
    for (Asteroid& asteroid : asteroid_list) {
        if (!asteroid.alive
            || (asteroid.current_system_id != 0
                && asteroid.current_system_id != station_state.current_system_id)
            || asteroid.motion == AsteroidMotion::Static) {
            continue;
        }

        const double boundary_radius = station_state.shield_radius + asteroid.radius;
        const sim::Vec2 relative_start = asteroid.previous_position - previous_shield_center;
        const sim::Vec2 relative_end = asteroid.body.position - shield_center;
        // Ищем момент входа в окружность щита
        const std::optional<double> entry = segment_circle_entry(
            relative_start,
            relative_end,
            boundary_radius
        );

        if (!entry && relative_end.length_squared() >= boundary_radius * boundary_radius) {
            continue;
        }

        const double parameter = entry.value_or(1.0);
        sim::Vec2 contact_offset = relative_start
            + (relative_end - relative_start) * parameter;

        if (contact_offset.length_squared() <= 1e-12) {
            contact_offset = relative_end;
        }

        const sim::Vec2 normal = contact_offset.length_squared() > 1e-12
            ? contact_offset.normalized()
            : sim::Vec2{1.0, 0.0};
        const sim::Vec2 contact_point = shield_center
            + normal * station_state.shield_radius;
        const sim::Vec2 relative_velocity = asteroid.body.velocity
            - station_point_velocity(contact_point);
        const double inward_speed = dot(relative_velocity, normal);

        // Отражаем только астероиды с движением внутрь
        if (inward_speed < 0.0) {
            const double inverse_mass = 1.0 / asteroid.body.mass
                + 1.0 / station_state.body.mass;
            const double impulse_magnitude = -1.35 * inward_speed / inverse_mass;
            const sim::Vec2 impulse = normal * impulse_magnitude;

            asteroid.body.velocity += impulse / asteroid.body.mass;
            station_state.body.velocity -= impulse / station_state.body.mass;
            station_state.body.angular_velocity -= cross(
                contact_point - station_state.body.position,
                impulse
            ) / station_state.body.inertia;

            push_event(
                SimulationEventType::ShieldImpact,
                contact_point,
                asteroid.body.velocity,
                asteroid.id
            );
        }

        // Оставляем астероид снаружи границы
        asteroid.body.position = shield_center
            + normal * (boundary_radius + 0.5);

        asteroid.shield_affected = true;
    }

}

// Проверяет удар астероида по станции
bool Simulation::asteroid_hits_station_structure(const Asteroid& asteroid) const {
    // Сначала проверяем основной корпус станции
    for (const StationCollider& collider : station_state.colliders) {
        const sim::Vec2 center = station_state.world_point(collider.local_center);

        if ((asteroid.body.position - center).length()
            <= asteroid.radius + collider.radius) {
            return true;
        }
    }

    // Затем проверяем пристыкованные корабли
    for (const Spacecraft& ship : spacecraft_list) {
        if (ship.current_system_id != station_state.current_system_id || !ship.docked()) {
            continue;
        }

        for (const CircleCollider& collider : ship.colliders) {
            const sim::Vec2 center = ship.body.position
                + sim::rotated(collider.local_center, ship.body.angle);

            if ((asteroid.body.position - center).length()
                <= asteroid.radius + collider.radius) {
                return true;
            }
        }
    }

    return false;
}

// Обрабатывает удары по корпусу станции
void Simulation::resolve_station_structure_collisions() {
    // Щит обычно останавливает астероид раньше корпуса
    for (Asteroid& asteroid : asteroid_list) {
        if (!asteroid.alive
            || (asteroid.current_system_id != 0
                && asteroid.current_system_id != station_state.current_system_id)
            || !asteroid_hits_station_structure(asteroid)) {
            continue;
        }

        // Передаем станции остаточный импульс удара
        if (asteroid.motion != AsteroidMotion::Static) {
            station_state.body.velocity += (
                asteroid.body.velocity - station_state.body.velocity
            ) * asteroid.body.mass / station_state.body.mass;
        }

        asteroid.alive = false;
        push_event(
            SimulationEventType::StationImpact,
            asteroid.body.position,
            asteroid.body.velocity,
            asteroid.id
        );
    }
}

// Обрабатывает столкновения с небесными телами
void Simulation::resolve_celestial_collisions() {
    if (active_star_system().name != "Solar System") {
        return;
    }

    // Общая проверка пути против Сатурна и Пана
    const auto hits_source = [&](
        const sim::Vec2& previous,
        const sim::Vec2& current,
        double radius
    ) -> const GravitySource* {
        for (const GravitySource& source : gravity_sources) {
            const bool hit = swept_relative_circle_hit(
                previous - source.previous_position,
                current - source.position,
                radius + source.radius
            );

            if (hit) {
                return &source;
            }
        }

        return nullptr;
    };

    // Контакт полностью разрушает свободный корабль
    for (Spacecraft& ship : spacecraft_list) {
        if (!ship.alive()
            || ship.current_system_id != active_star_system_id
            || ship.docked()) {
            continue;
        }

        const GravitySource* source = hits_source(
            ship.previous_position,
            ship.body.position,
            ship.bounding_radius
        );

        if (source) {
            damage_spacecraft(
                ship,
                ship.maximum_hit_points,
                ship.body.position
            );
            push_event(
                SimulationEventType::CelestialImpact,
                ship.body.position,
                ship.body.velocity,
                ship.id
            );
        }
    }

    // Ракеты и снаряды просто удаляются
    for (Missile& missile : missile_list) {
        if (missile.alive
            && missile.current_system_id == active_star_system_id
            && hits_source(
            missile.previous_position,
            missile.body.position,
            missile.collision_radius
        )) {
            missile.alive = false;
        }
    }

    for (Projectile& projectile : projectile_list) {
        if (projectile.alive
            && projectile.current_system_id == active_star_system_id
            && hits_source(
            projectile.previous_position,
            projectile.body.position,
            projectile.radius
        )) {
            projectile.alive = false;
        }
    }

    // Астероиды также удаляются после контакта
    for (Asteroid& asteroid : asteroid_list) {
        if (asteroid.alive
            && (asteroid.current_system_id == 0
                || asteroid.current_system_id == active_star_system_id)
            && hits_source(
            asteroid.previous_position,
            asteroid.body.position,
            asteroid.radius
        )) {
            asteroid.alive = false;
        }
    }
}

// Наносит урон кораблю
void Simulation::damage_spacecraft(
    Spacecraft& ship,
    double damage,
    const sim::Vec2& impact_position
) {
    if (!ship.alive() || damage <= 0.0) {
        return;
    }

    // Списываем прочность с ограничением до нуля
    ship.hit_points = std::max(0.0, ship.hit_points - damage);

    if (ship.alive()) {
        return;
    }

    // После разрушения выключаем системы корабля
    for (Engine& engine : ship.engines) {
        engine.active = false;
        engine.actual_thrust = 0.0;
        engine.reversing = false;
    }

    ship.docking_assist_port.reset();
    push_event(
        SimulationEventType::SpacecraftDestroyed,
        impact_position,
        ship.body.velocity,
        ship.id
    );
}

} // namespace sim
