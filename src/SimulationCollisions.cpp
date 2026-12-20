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
        if (!missile.alive) {
            continue;
        }

        for (Asteroid& asteroid : asteroid_list) {
            if (!asteroid.alive
                || asteroid.current_system_id != missile.current_system_id) {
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
                asteroid.current_system_id,
                asteroid.body.position,
                asteroid.body.velocity,
                asteroid.id
            );
            score_value += 100;
            break;
        }

        if (!missile.alive) {
            continue;
        }

        // Затем проверяем попадания ракет по чужим кораблям
        for (Spacecraft& ship : spacecraft_list) {
            if (!ship.alive()
                || ship.current_system_id != missile.current_system_id
                || ship.id == missile.owner_ship_id
                || ship.warp_drive.state == WarpState::Transit) {
                continue;
            }

            bool collision = false;

            // Проверяем все круги составного корпуса,
            // неконтактный взрыватель тот же, что у астероидов (+5.0 м)
            for (const CircleCollider& collider : ship.colliders) {
                const sim::Vec2 current_center = ship.body.position
                    + sim::rotated(collider.local_center, ship.body.angle);
                const sim::Vec2 previous_center = ship.previous_position
                    + sim::rotated(collider.local_center, ship.body.angle);

                collision = swept_relative_circle_hit(
                    missile.previous_position - previous_center,
                    missile.body.position - current_center,
                    missile.collision_radius + collider.radius + 5.0
                );

                if (collision) {
                    break;
                }
            }

            if (!collision) {
                continue;
            }

            missile.alive = false;

            // Переводим кинетическую энергию ракеты в урон, как у снарядов
            const double impact_energy = 0.5 * missile.body.mass
                * (missile.body.velocity - ship.body.velocity).length_squared();
            damage_spacecraft(
                ship,
                impact_energy / ship.impact_energy_per_hit_point,
                missile.body.position
            );
            break;
        }
    }

    // Затем проверяем снаряды рельсотрона
    for (Projectile& projectile : projectile_list) {
        if (!projectile.alive) {
            continue;
        }

        for (Asteroid& asteroid : asteroid_list) {
            if (!asteroid.alive
                || asteroid.current_system_id != projectile.current_system_id) {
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
                asteroid.current_system_id,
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
        if (!projectile.alive) {
            continue;
        }

        for (Spacecraft& ship : spacecraft_list) {
            if (!ship.alive()
                || ship.current_system_id != projectile.current_system_id
                || ship.id == projectile.owner_ship_id
                || ship.warp_drive.state == WarpState::Transit) {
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
        if (!asteroid.alive) {
            continue;
        }

        for (Spacecraft& ship : spacecraft_list) {
            if (!ship.physically_present_in(asteroid.current_system_id) || ship.docked()) {
                continue;
            }

            // Быстро отбрасываем заведомо далекие пары
            const sim::Vec2 body_relative_start = ship.previous_position
                - asteroid.previous_position;
            const sim::Vec2 body_relative_end = ship.body.position
                - asteroid.body.position;
            const double broad_phase_radius = ship.bounding_radius
                + asteroid.radius + 100.0;

            if (closest_relative_segment_point(
                    body_relative_start,
                    body_relative_end
                ).length_squared() > broad_phase_radius * broad_phase_radius) {
                continue;
            }

            const CircleCollider* contact_collider = nullptr;
            sim::Vec2 previous_collider_center;
            sim::Vec2 current_collider_center;
            double contact_fraction = std::numeric_limits<double>::max();

            // Ищем самый ранний контакт составного корпуса
            for (const CircleCollider& collider : ship.colliders) {
                const sim::Vec2 current_center = ship.body.position
                    + sim::rotated(collider.local_center, ship.body.angle);
                const sim::Vec2 previous_center = ship.previous_position
                    + sim::rotated(collider.local_center, ship.body.angle);
                const sim::Vec2 relative_start = previous_center
                    - asteroid.previous_position;
                const sim::Vec2 relative_end = current_center - asteroid.body.position;
                const double combined_radius = collider.radius + asteroid.radius;
                const std::optional<double> entry = segment_circle_entry(
                    relative_start,
                    relative_end,
                    combined_radius
                );

                if (entry && *entry < contact_fraction) {
                    contact_collider = &collider;
                    previous_collider_center = previous_center;
                    current_collider_center = current_center;
                    contact_fraction = *entry;
                }
            }

            if (!contact_collider) {
                continue;
            }

            const sim::Vec2 ship_position_at_contact = ship.previous_position
                + (ship.body.position - ship.previous_position) * contact_fraction;
            const sim::Vec2 asteroid_position_at_contact = asteroid.previous_position
                + (asteroid.body.position - asteroid.previous_position) * contact_fraction;
            const sim::Vec2 ship_position_at_end = ship.body.position;
            const sim::Vec2 asteroid_position_at_end = asteroid.body.position;
            const sim::Vec2 collider_center_at_contact = previous_collider_center
                + (current_collider_center - previous_collider_center) * contact_fraction;

            // Строим нормаль от астероида к кораблю в момент первого касания
            sim::Vec2 normal = collider_center_at_contact - asteroid_position_at_contact;

            if (normal.length_squared() <= 1e-12) {
                normal = ship_position_at_contact - asteroid_position_at_contact;
            }

            normal = normal.length_squared() > 1e-12
                ? normal.normalized()
                : sim::Vec2{1.0, 0.0};

            // Считаем скорость именно в точке удара
            const sim::Vec2 contact_point = asteroid_position_at_contact
                + normal * asteroid.radius;

            ship.body.position = ship_position_at_contact;
            asteroid.body.position = asteroid_position_at_contact;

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

                // Доходим до конца шага уже с послестолкновительными скоростями
                const double remaining_time = last_time_step
                    * (1.0 - contact_fraction);
                ship.body.position = ship_position_at_contact
                    + ship.body.velocity * remaining_time;
                asteroid.body.position = asteroid_position_at_contact
                    + asteroid.body.velocity * remaining_time;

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
            } else {
                ship.body.position = ship_position_at_end;
                asteroid.body.position = asteroid_position_at_end;
            }

            // Раздвигаем тела только на глубину контакта
            const sim::Vec2 corrected_collider_center = ship.body.position
                + sim::rotated(contact_collider->local_center, ship.body.angle);
            const sim::Vec2 current_offset = corrected_collider_center
                - asteroid.body.position;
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
    for (Spacecraft& ship : spacecraft_list) {
        if (!ship.physically_present() || ship.docked()) {
            continue;
        }

        for (OrbitalStation& station : station_list) {
            if (station.current_system_id != ship.current_system_id) {
                continue;
            }

            for (const CircleCollider& ship_collider : ship.colliders) {
                const Vec2 ship_center = ship.body.position
                    + rotated(ship_collider.local_center, ship.body.angle);

                if (collider_in_docking_corridor(
                    station,
                    ship,
                    ship_collider,
                    ship_center
                )) {
                    continue;
                }

                for (const StationCollider& station_collider : station.colliders) {
                    const Vec2 station_center = station.world_point(
                        station_collider.local_center
                    );
                    const Vec2 offset = ship_center - station_center;
                    const double minimum_distance = ship_collider.radius
                        + station_collider.radius;

                    if (offset.length_squared()
                        >= minimum_distance * minimum_distance) {
                        continue;
                    }

                    const Vec2 normal = offset.length_squared() > 1e-12
                        ? offset.normalized()
                        : Vec2{1.0, 0.0};
                    const Vec2 contact_point = station_center
                        + normal * station_collider.radius;
                    const Vec2 relative_velocity = ship.body.velocity
                        - station_point_velocity(station, contact_point);
                    const double inward_speed = dot(relative_velocity, normal);

                    if (inward_speed < 0.0) {
                        const double inverse_mass = 1.0 / ship.body.mass
                            + 1.0 / station.body.mass;
                        const double impulse_magnitude = -1.1 * inward_speed
                            / inverse_mass;
                        const Vec2 impulse = normal * impulse_magnitude;

                        ship.body.velocity += impulse / ship.body.mass;
                        station.body.velocity -= impulse / station.body.mass;
                        const double impact_energy = 0.5 / inverse_mass
                            * inward_speed * inward_speed;
                        damage_spacecraft(
                            ship,
                            impact_energy / ship.impact_energy_per_hit_point,
                            contact_point
                        );
                    }

                    ship.body.position += normal * (
                        minimum_distance - std::sqrt(offset.length_squared()) + 0.1
                    );
                    break;
                }
            }
        }
    }
}

// Обрабатывает щит и корпус станции
void Simulation::resolve_station_collisions() {
    // Сначала работает щит, затем твердая конструкция
    resolve_shield_boundary_collisions();
    resolve_station_structure_collisions();
}

// Отражает астероиды от границы щита
void Simulation::resolve_shield_boundary_collisions() {
    for (OrbitalStation& station : station_list) {
        const Vec2 shield_center = station.structural_origin();
        const Vec2 previous_shield_center = station.previous_position
            - rotated(station.center_of_mass_offset, station.body.angle);

        for (Asteroid& asteroid : asteroid_list) {
            if (!asteroid.alive
                || asteroid.current_system_id != station.current_system_id) {
                continue;
            }

            const double boundary_radius = station.shield_radius + asteroid.radius;
            const Vec2 relative_start = asteroid.previous_position
                - previous_shield_center;
            const Vec2 relative_end = asteroid.body.position - shield_center;
            const std::optional<double> entry = segment_circle_entry(
                relative_start,
                relative_end,
                boundary_radius
            );

            if (!entry
                && relative_end.length_squared()
                    >= boundary_radius * boundary_radius) {
                continue;
            }

            if (asteroid.motion == AsteroidMotion::Static) {
                asteroid.motion = AsteroidMotion::Gravitating;
            }

            Vec2 contact_offset = relative_start
                + (relative_end - relative_start) * entry.value_or(1.0);

            if (contact_offset.length_squared() <= 1e-12) {
                contact_offset = relative_end;
            }

            const Vec2 normal = contact_offset.length_squared() > 1e-12
                ? contact_offset.normalized()
                : Vec2{1.0, 0.0};
            const Vec2 contact_point = shield_center
                + normal * station.shield_radius;
            const Vec2 relative_velocity = asteroid.body.velocity
                - station_point_velocity(station, contact_point);
            const double inward_speed = dot(relative_velocity, normal);

            if (inward_speed < 0.0) {
                const double inverse_mass = 1.0 / asteroid.body.mass
                    + 1.0 / station.body.mass;
                const Vec2 impulse = normal
                    * (-1.35 * inward_speed / inverse_mass);

                asteroid.body.velocity += impulse / asteroid.body.mass;
                station.body.velocity -= impulse / station.body.mass;
                station.body.angular_velocity -= cross(
                    contact_point - station.body.position,
                    impulse
                ) / station.body.inertia;

                push_event(
                    SimulationEventType::ShieldImpact,
                    asteroid.current_system_id,
                    contact_point,
                    asteroid.body.velocity,
                    asteroid.id
                );
            }

            asteroid.body.position = shield_center
                + normal * (boundary_radius + 0.5);
            asteroid.shield_affected = true;
        }
    }
}

// Проверяет удар астероида по станции
bool Simulation::asteroid_hits_station_structure(
    const OrbitalStation& station,
    const Asteroid& asteroid
) const {
    for (const StationCollider& collider : station.colliders) {
        const Vec2 center = station.world_point(collider.local_center);

        if ((asteroid.body.position - center).length()
            <= asteroid.radius + collider.radius) {
            return true;
        }
    }

    for (const Spacecraft& ship : spacecraft_list) {
        if (!ship.physically_present_in(station.current_system_id) || !ship.docking || ship.docking->station_id != station.id) {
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

// Проверяем именно твёрдый объём в позе выхода: щиты и широкие радиусы станции не препятствия.
bool Simulation::warp_exit_clear(const Spacecraft& ship, const StarSystem& system, Vec2 exit, double angle) const {
    if (!std::isfinite(exit.x) || !std::isfinite(exit.y) || !std::isfinite(angle)) return false;
    const auto overlaps = [](Vec2 lhs, double a, Vec2 rhs, double b, bool contact_blocks) {
        const auto sum = a + b;
        const auto delta = (lhs - rhs).length_squared();
        if (!std::isfinite(delta) || !travel::valid_quantity(a) || !travel::valid_quantity(b) ||
            !std::isfinite(sum)) return true;
        return contact_blocks ? delta <= sum * sum : delta < sum * sum;
    };
    // Небесные контакты в интеграторе используют широкий радиус и включают касание.
    for (const auto& body : system.celestial_bodies) {
        if (body.type != CelestialBodyType::AsteroidBelt &&
            overlaps(exit, ship.bounding_radius, body.body.position, body.radius, true)) return false;
    }
    const auto blocked_hull = [&](Vec2 center, double radius) {
        for (const auto& rock : asteroid_list) {
            if (rock.alive && rock.current_system_id == system.id &&
                overlaps(center, radius, rock.body.position, rock.radius, true)) return true;
        }
        // Конструкция станции блокирует только пересечение, как resolve_spacecraft_station_collisions.
        for (const auto& station : station_list) {
            if (station.current_system_id != system.id) continue;
            for (const auto& collider : station.colliders) {
                if (overlaps(center, radius, station.world_point(collider.local_center),
                             collider.radius, false)) return true;
            }
        }
        for (const auto& other : spacecraft_list) {
            if (other.id == ship.id || !other.physically_present_in(system.id)) continue;
            if (other.colliders.empty()) {
                if (overlaps(center, radius, other.body.position, other.bounding_radius, false)) return true;
                continue;
            }
            for (const auto& collider : other.colliders) {
                const auto point = other.body.position + rotated(collider.local_center, other.body.angle);
                if (overlaps(center, radius, point, collider.radius, false)) return true;
            }
        }
        return false;
    };
    if (ship.colliders.empty()) return !blocked_hull(exit, ship.bounding_radius);
    for (const auto& collider : ship.colliders) {
        if (blocked_hull(exit + rotated(collider.local_center, angle), collider.radius)) return false;
    }
    return true;
}

// Обрабатывает удары по корпусу станции
void Simulation::resolve_station_structure_collisions() {
    for (OrbitalStation& station : station_list) {
        for (Asteroid& asteroid : asteroid_list) {
            if (!asteroid.alive
                || asteroid.current_system_id != station.current_system_id
                || !asteroid_hits_station_structure(station, asteroid)) {
                continue;
            }

            if (asteroid.motion != AsteroidMotion::Static) {
                const Vec2 contact_point = asteroid.body.position;
                const Vec2 relative_momentum = (
                    asteroid.body.velocity
                    - station_point_velocity(station, contact_point)
                ) * asteroid.body.mass;

                station.body.apply_impulse_at_point(
                    relative_momentum,
                    contact_point
                );
            }

            asteroid.alive = false;
            push_event(
                SimulationEventType::StationImpact,
                asteroid.current_system_id,
                asteroid.body.position,
                asteroid.body.velocity,
                asteroid.id
            );
        }
    }
}

// Обрабатывает столкновения с небесными телами
void Simulation::resolve_celestial_collisions() {
    const auto hits_body = [&](
        std::uint32_t system_id,
        const sim::Vec2& previous,
        const sim::Vec2& current,
        double radius
    ) -> const CelestialBody* {
        const StarSystem* system = find_star_system(system_id);

        if (!system) {
            return nullptr;
        }

        for (const CelestialBody& body : system->celestial_bodies) {
            if (body.type == CelestialBodyType::AsteroidBelt) {
                continue;
            }

            const sim::Vec2 previous_body_position = physical_celestial_position_at(
                system_id,
                body.id,
                simulation_time - last_time_step
            );
            const sim::Vec2 current_body_position = physical_celestial_position_at(
                system_id,
                body.id,
                simulation_time
            );
            const bool hit = swept_relative_circle_hit(
                previous - previous_body_position,
                current - current_body_position,
                radius + body.radius
            );

            if (hit) {
                return &body;
            }
        }

        return nullptr;
    };

    // Контакт полностью разрушает свободный корабль
    for (Spacecraft& ship : spacecraft_list) {
        if (!ship.physically_present() || ship.docked()) {
            continue;
        }

        const CelestialBody* body = hits_body(
            ship.current_system_id,
            ship.previous_position,
            ship.body.position,
            ship.bounding_radius
        );

        if (body) {
            damage_spacecraft(
                ship,
                ship.maximum_hit_points,
                ship.body.position
            );
            push_event(
                SimulationEventType::CelestialImpact,
                ship.current_system_id,
                ship.body.position,
                ship.body.velocity,
                ship.id
            );
        }
    }

    // Ракеты и снаряды просто удаляются
    for (Missile& missile : missile_list) {
        if (missile.alive
            && hits_body(
            missile.current_system_id,
            missile.previous_position,
            missile.body.position,
            missile.collision_radius
        )) {
            missile.alive = false;
        }
    }

    for (Projectile& projectile : projectile_list) {
        if (projectile.alive
            && hits_body(
            projectile.current_system_id,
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
            && hits_body(
            asteroid.current_system_id,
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

    ship.docking_assist.reset();
    ship.warp_drive = {};
    push_event(
        SimulationEventType::SpacecraftDestroyed,
        ship.current_system_id,
        impact_position,
        ship.body.velocity,
        ship.id
    );
}

} // namespace sim
