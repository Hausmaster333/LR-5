#include "sweep.hpp"
#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <unordered_map>
#include <utility>

namespace sim {

namespace {

// Общая геометрия свободного корпуса. Управление требуется только для стыковки.
struct ContactHull {
    ecs::Entity entity;
    std::uint32_t id;
    std::uint32_t system;
    BodyView<false> body;
    const Vec2& previous_position;
    double previous_angle;
    const AssemblyMass& assembly_mass;
    double bounding_radius;
    const std::vector<CircleCollider>& colliders;
    const Health* health;

    Vec2 world_point(Vec2 local) const {
        return body.position + rotated(local - assembly_mass.center, body.angle);
    }

    Vec2 previous_world_point(Vec2 local) const {
        return previous_position + rotated(local - assembly_mass.center, previous_angle);
    }
};

void visit_free_hulls(WorldRegistry& world, auto visit) {
    for (auto [entity, hull, address, motion, previous, mass, shape, rigid, identity] :
        world.view<Hull, Location, Kinematics, PreviousTransform, AssemblyMass, CollisionShape, RigidBody, Identity>()) {
        const auto* local = std::get_if<InSystem>(&address.value);
        if (!local || world.try_get<StationOrbit>(entity)) continue;
        const auto* health = world.try_get<Health>(entity);
        if (health && health->hit_points <= 0) continue;
        visit(ContactHull{entity, identity.id, local->system, WorldRegistry::body<false>(motion, rigid),
            previous.position, previous.angle, mass, hull.bounding_radius, shape.colliders, health});
    }
}

} // namespace

// Широкая фаза отсекает только заведомо раздельные области. Точный порядок
// разрешения контактов задаёт обход свободных корпусов.
struct Simulation::ContactRegions {
    // Сортируем проекции на более длинную ось системы. В узкую фазу
    // попадают только пары с пересечением обоих интервалов движения.
    struct Sweep {
        ecs::Entity entity;
        Vec2 low;
        Vec2 high;
        const Vec2* position;
        double extent;
    };

    static ContactHull contact_hull(WorldRegistry& world, ecs::Entity entity) {
        const auto& previous = world.get<PreviousTransform>(entity);
        return {entity, world.identity_of(entity), std::get<InSystem>(world.get<Location>(entity).value).system,
            WorldRegistry::body<false>(world.get<Kinematics>(entity), world.get<RigidBody>(entity)),
            previous.position, previous.angle, world.get<AssemblyMass>(entity),
            world.get<Hull>(entity).bounding_radius, world.get<CollisionShape>(entity).colliders,
            world.try_get<Health>(entity)};
    }

    static bool resolve_pair(Simulation& simulation, ContactHull a, ContactHull b, bool swept) {
        if ((a.health && a.health->hit_points <= 0) || (b.health && b.health->hit_points <= 0)) return false;
        bool displaced = false;
        for (const auto& left : a.colliders) {
            for (const auto& right : b.colliders) {
                const auto p = a.world_point(left.local_center);
                const auto q = b.world_point(right.local_center);
                const auto end = q - p;
                const auto radius = left.radius + right.radius;
                auto offset = end;
                if (swept) {
                    const auto start = b.previous_world_point(right.local_center) - a.previous_world_point(left.local_center);
                    if (start.length_squared() >= radius * radius) {
                        auto entry = segment_circle_entry(start, end, radius);
                        if (!entry) continue;
                        offset = start + (end - start) * *entry;
                    } else if (start.length_squared() > 1e-18 && dot(start, end) < 0) {
                        offset = start;
                    }
                }
                if (!swept && end.length_squared() > radius * radius) continue;
                const auto normal = offset.length_squared() > 1e-18 ? offset.normalized() : Vec2{1, 0};
                const double depth = radius - dot(end, normal);
                if (depth < 0) continue;
                const double weight = a.body.mass / (a.body.mass + b.body.mass);
                const auto correction = normal * depth;
                a.body.position -= correction * (1 - weight);
                b.body.position += correction * weight;
                displaced |= depth > 1e-6;

                const auto point = a.world_point(left.local_center) + normal * left.radius;
                const auto speed = dot(simulation.point_velocity(b.body, point) - simulation.point_velocity(a.body, point), normal);
                if (speed >= 0) continue;
                const auto arm_a = cross(point - a.body.position, normal);
                const auto arm_b = cross(point - b.body.position, normal);
                const auto inverse = 1 / a.body.mass + 1 / b.body.mass +
                    arm_a * arm_a / a.body.inertia + arm_b * arm_b / b.body.inertia;
                constexpr double restitution = 0.1;
                const auto impulse = normal * (-(1 + restitution) * speed / inverse);
                a.body.apply_impulse_at_point(impulse * -1, point);
                b.body.apply_impulse_at_point(impulse, point);
                const auto loss = 0.5 * (1 - restitution * restitution) * speed * speed / inverse;
                if (a.health) simulation.apply_damage(a.entity, loss * (1 - weight) / a.health->impact_energy_per_hit_point, point);
                if (b.health) simulation.apply_damage(b.entity, loss * weight / b.health->impact_energy_per_hit_point, point);
                if ((a.health && a.health->hit_points <= 0) || (b.health && b.health->hit_points <= 0)) return displaced;
            }
        }
        return displaced;
    }

    struct Bounds {
        Vec2 low{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
        Vec2 high{-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
        std::vector<Sweep> sweeps;
        Vec2 drift{};
        bool station{};
        bool celestial{};

        void include(Vec2 start, Vec2 end, double extent) {
            // Допуск на округление при переводе локальных коллайдеров в мировые координаты.
            extent += 8 * std::numeric_limits<double>::epsilon() *
                std::max({1.0, std::abs(start.x), std::abs(start.y), std::abs(end.x), std::abs(end.y), extent});
            low.x = std::min(low.x, std::min(start.x, end.x) - extent);
            low.y = std::min(low.y, std::min(start.y, end.y) - extent);
            high.x = std::max(high.x, std::max(start.x, end.x) + extent);
            high.y = std::max(high.y, std::max(start.y, end.y) + extent);
        }

        bool overlaps(Vec2 start, Vec2 end, double extent) const {
            return std::min(start.x, end.x) - extent <= high.x && std::max(start.x, end.x) + extent >= low.x &&
                std::min(start.y, end.y) - extent <= high.y && std::max(start.y, end.y) + extent >= low.y;
        }
    };

    std::unordered_map<std::uint32_t, Bounds> systems;
    bool check_stations{};
    bool check_bodies{};

    explicit ContactRegions(Simulation& simulation) {
        auto& world = simulation.world_entities();
        auto collect = [&]<class Mode>() {
            for (auto [entity, mode, hull, location, motion, previous, mass, shape] :
                world.view<Mode, Hull, Location, Kinematics, PreviousTransform, AssemblyMass, CollisionShape>()) {
                const auto* local = std::get_if<InSystem>(&location.value);
                if (!local) continue;
                // Норма L1 ограничивает проекцию повёрнутого смещения на любую ось.
                double extent = hull.bounding_radius;
                for (const auto& circle : shape.colliders)
                    extent = std::max(extent, std::abs(circle.local_center.x) + std::abs(circle.local_center.y) + circle.radius);
                extent += std::abs(mass.center.x) + std::abs(mass.center.y);
                if (!shape.colliders.empty()) {
                    auto& bounds = systems[local->system];
                    // Общий перенос вычитается у всех в один момент времени.
                    // Так параллельный орбитальный полёт не создаёт ложных пар.
                    const auto& p = previous.position;
                    if (bounds.sweeps.empty()) bounds.drift = motion.position - p;
                    const auto q = motion.position - bounds.drift;
                    const double pad = extent + 8 * std::numeric_limits<double>::epsilon() *
                        std::max({std::abs(p.x), std::abs(p.y), std::abs(motion.position.x), std::abs(motion.position.y)});
                    bounds.sweeps.push_back({entity, {std::min(p.x, q.x) - pad, std::min(p.y, q.y) - pad},
                        {std::max(p.x, q.x) + pad, std::max(p.y, q.y) + pad}, &motion.position, pad});
                }
                systems[local->system].include(previous.position, motion.position, extent);
            }
        };
        collect.template operator()<FlightControl>();
        collect.template operator()<BallisticMotion>();
    }

    void resolve_hull_contacts(Simulation& simulation) {
        auto& world = simulation.world_entities();
        // Повторная проекция нужна только при цепочке контактов.
        for (auto& [id, bounds] : systems) {
            auto& items = bounds.sweeps;
            if (items.size() < 2) continue;
            const auto span = bounds.high - bounds.low;
            const bool vertical = span.y > span.x;
            constexpr int max_passes = 16;
            for (int pass = 0; pass < max_passes; ++pass) {
                if (pass) {
                    for (auto& item : items) {
                        const auto p = *item.position;
                        const auto radius = item.extent;
                        item.low = p - Vec2{radius, radius};
                        item.high = p + Vec2{radius, radius};
                        bounds.include(p, p, radius);
                    }
                }
                bool moved = false;
                visit_sweep_pairs(items, vertical, [](const Sweep& item) { return item.entity.index; },
                    [&](const Sweep& a, const Sweep& b) {
                        moved |= resolve_pair(simulation, contact_hull(world, a.entity),
                            contact_hull(world, b.entity), pass == 0);
                    });
                if (!moved) break;
            }
        }
    }

    void check_environment(const Simulation& simulation) {
        for (const auto& station : simulation.station_list) {
            const auto found = systems.find(station.current_system_id);
            if (found == systems.end()) continue;
            for (const auto& circle : station.colliders) {
                const auto center = station.world_point(circle.local_center);
                if (found->second.overlaps(center, center, circle.radius)) {
                    found->second.station = true;
                    check_stations = true;
                    break;
                }
            }
        }
        for (auto& [id, bounds] : systems) {
            // Контакт со станцией может сдвинуть корабль за исходную границу.
            bounds.celestial = bounds.station;
            if (const auto* system = simulation.find_star_system(id)) {
                for (const auto& body : system->celestial_bodies) {
                    if (bounds.overlaps(body.previous_position, body.body.position, body.radius)) {
                        bounds.celestial = true;
                        break;
                    }
                }
            }
            check_bodies |= bounds.celestial;
        }
    }
};

// Обрабатывает попадания и столкновения
void Simulation::resolve_collisions() {
    // Сначала проверяем попадания ракет по астероидам
    for (MissileWrite& missile : missile_list) {
        if (!missile.alive) {
            continue;
        }

        for (AsteroidWrite& asteroid : asteroid_list) {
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
            break;
        }

        if (!missile.alive) {
            continue;
        }

        if (hit_damageable(missile.owner_ship_id, missile.current_system_id, missile.previous_position,
            missile.body, missile.collision_radius + 5.0)) missile.alive = false;
    }

    // Затем проверяем снаряды рельсотрона
    for (ProjectileWrite& projectile : projectile_list) {
        if (!projectile.alive) {
            continue;
        }

        for (AsteroidWrite& asteroid : asteroid_list) {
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
            break;
        }
    }

    // После оружия обрабатываем контакты крупных объектов
    resolve_projectile_contacts();
    resolve_spacecraft_asteroid_collisions();
    ContactRegions regions(*this);
    regions.resolve_hull_contacts(*this);
    regions.check_environment(*this);
    if (regions.check_stations) resolve_spacecraft_station_collisions(&regions);
    resolve_station_collisions();
    resolve_celestial_collisions(regions);
}

// Проверяет попадания снарядов в корабли
void Simulation::resolve_projectile_contacts() {
    // Каждый снаряд проверяется против чужих кораблей
    for (ProjectileWrite& projectile : projectile_list) {
        if (!projectile.alive) {
            continue;
        }

        if (hit_damageable(projectile.owner_ship_id, projectile.current_system_id, projectile.previous_position,
            projectile.body, projectile.radius)) projectile.alive = false;
    }
}

bool Simulation::hit_damageable(std::uint32_t owner, std::uint32_t system, Vec2 start,
    const RigidBody2D& round, double radius) {
    auto& world = world_entities();
    for (auto [entity, health, shape, identity, address, motion, previous, mass] :
        world.view<Health, CollisionShape, Identity, Location, Kinematics, PreviousTransform, AssemblyMass>()) {
        if (identity.id == owner || health.hit_points <= 0 || std::holds_alternative<InTransit>(address.value)
            || SystemAddress<true>{address, world} != system) continue;
        const auto center = mass.center;
        for (const auto& circle : shape.colliders) {
            const auto offset = circle.local_center - center;
            const auto from = previous.position + rotated(offset, previous.angle);
            const auto to = motion.position + rotated(offset, motion.angle);
            if (!swept_relative_circle_hit(start - from, round.position - to, radius + circle.radius)) continue;
            const auto energy = 0.5 * round.mass * (round.velocity - motion.velocity).length_squared();
            apply_damage(entity, energy / health.impact_energy_per_hit_point, round.position);
            return true;
        }
    }
    return false;
}

// Передает импульс кораблю и астероиду
void Simulation::resolve_spacecraft_asteroid_collisions() {
    if (asteroid_list.empty()) return;
    std::unordered_map<std::uint32_t, std::vector<ContactHull>> hulls;
    visit_free_hulls(world_entities(), [&](const ContactHull& hull) {
        if (!hull.colliders.empty()) hulls[hull.system].push_back(hull);
    });
    for (AsteroidWrite& asteroid : asteroid_list) {
        if (!asteroid.alive) {
            continue;
        }

        auto group = hulls.find(asteroid.current_system_id);
        if (group == hulls.end()) continue;
        for (auto& ship : group->second) {
            if (ship.health && ship.health->hit_points <= 0) continue;

            // Быстро отбрасываем заведомо далекие пары
            const sim::Vec2 body_relative_start = ship.previous_position
                - asteroid.previous_position;
            const sim::Vec2 body_relative_end = ship.body.position
                - asteroid.body.position;
            const double broad_phase_radius = ship.bounding_radius
                + ship.assembly_mass.center_radius + asteroid.radius;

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
                const sim::Vec2 current_center = ship.world_point(collider.local_center);
                const sim::Vec2 previous_center = ship.previous_world_point(collider.local_center);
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
                if (ship.health && clock.time() - asteroid.last_ship_hit_time >= 0.4) {
                    const double effective_mass = 1.0 / effective_inverse_mass;
                    const double impact_energy = 0.5 * effective_mass
                        * closing_speed * closing_speed;

                    apply_damage(
                        ship.entity,
                        impact_energy / ship.health->impact_energy_per_hit_point,
                        contact_point
                    );
                    asteroid.last_ship_hit_time = clock.time();
                }
            } else {
                ship.body.position = ship_position_at_end;
                asteroid.body.position = asteroid_position_at_end;
            }

            // Раздвигаем тела только на глубину контакта
            const sim::Vec2 corrected_collider_center = ship.world_point(contact_collider->local_center);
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
void Simulation::resolve_spacecraft_station_collisions(const ContactRegions* regions) {
    if (station_list.empty()) return;
    // Сохраняем исходный порядок обработки станций внутри каждой системы.
    std::unordered_map<std::uint32_t, std::vector<const OrbitalStationRead*>> stations_by_system;
    for (const auto& station : std::as_const(station_list)) {
        if (regions) {
            const auto found = regions->systems.find(station.current_system_id);
            if (found == regions->systems.end() || !found->second.station) continue;
        }
        stations_by_system[station.current_system_id].push_back(&station);
    }
    visit_free_hulls(world_entities(), [&](ContactHull ship) {
        const auto group = stations_by_system.find(ship.system);
        if (group == stations_by_system.end()) return;
        for (const auto* local : group->second) {
            const auto& base = *local;

            for (const CircleCollider& ship_collider : ship.colliders) {
                const Vec2 ship_center = ship.world_point(ship_collider.local_center);

                for (const StationCollider& station_collider : base.colliders) {
                    const Vec2 station_center = base.world_point(
                        station_collider.local_center
                    );
                    const Vec2 offset = ship_center - station_center;
                    const double minimum_distance = ship_collider.radius
                        + station_collider.radius;

                    if (offset.length_squared()
                        >= minimum_distance * minimum_distance) {
                        continue;
                    }

                    // Коридор относится ко всему коллайдеру корабля. Проверяем при первом пересечении.
                    if (const auto* vessel = find_spacecraft(ship.id);
                        vessel && collider_in_docking_corridor(base, *vessel, ship_collider, ship_center)) break;
                    auto station = write_docking_host(base.id).value();
                    const Vec2 normal = offset.length_squared() > 1e-12
                        ? offset.normalized()
                        : Vec2{1.0, 0.0};
                    const Vec2 contact_point = station_center
                        + normal * station_collider.radius;
                    const Vec2 relative_velocity = point_velocity(ship.body, contact_point)
                        - point_velocity(station.body, contact_point);
                    const double inward_speed = dot(relative_velocity, normal);

                    if (inward_speed < 0.0) {
                        const auto ship_arm = cross(contact_point - ship.body.position, normal);
                        const auto station_arm = cross(contact_point - station.body.position, normal);
                        const double inverse_mass = 1.0 / ship.body.mass + 1.0 / station.body.mass
                            + ship_arm * ship_arm / ship.body.inertia
                            + station_arm * station_arm / station.body.inertia;
                        const double impulse_magnitude = -1.1 * inward_speed
                            / inverse_mass;
                        const Vec2 impulse = normal * impulse_magnitude;

                        ship.body.apply_impulse_at_point(impulse, contact_point);
                        station.body.apply_impulse_at_point(impulse * -1.0, contact_point);
                        const double impact_energy = 0.5 / inverse_mass
                            * inward_speed * inward_speed;
                        if (ship.health) {
                            apply_damage(ship.entity, impact_energy / ship.health->impact_energy_per_hit_point, contact_point);
                        }
                    }

                    const auto correction = normal * (minimum_distance - offset.length() + 0.1);
                    const auto ratio = ship.body.mass / (ship.body.mass + station.body.mass);
                    ship.body.position += correction * (1.0 - ratio);
                    station.body.position -= correction * ratio;
                    break;
                }
            }
        }
    });
}

// Обрабатывает щит и корпус станции
void Simulation::resolve_station_collisions() {
    // Сначала работает щит, затем твердая конструкция
    resolve_shield_boundary_collisions();
    resolve_station_structure_collisions();
}

// Отражает астероиды от границы щита
void Simulation::resolve_shield_boundary_collisions() {
    for (const auto& station : std::as_const(station_list)) {
        if (station.shield_radius <= 0) continue;
        auto& world = world_entities();
        auto body = WorldRegistry::body<false>(world, world.resolve(station.id));
        const Vec2 shield_center = station.structural_origin();
        const Vec2 previous_shield_center = station.previous_position
            - rotated(station.center_of_mass_offset, station.previous_angle);

        for (AsteroidWrite& asteroid : asteroid_list) {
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
                - point_velocity(station.body, contact_point);
            const double inward_speed = dot(relative_velocity, normal);

            if (inward_speed < 0.0) {
                const double arm = cross(contact_point - body.position, normal);
                const double inverse_mass = 1.0 / asteroid.body.mass
                    + 1.0 / body.mass + arm * arm / body.inertia;
                const Vec2 impulse = normal
                    * (-1.35 * inward_speed / inverse_mass);

                asteroid.body.velocity += impulse / asteroid.body.mass;
                body.apply_impulse_at_point(-impulse, contact_point);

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
    const OrbitalStationRead& station,
    const AsteroidRead& asteroid
) const {
    for (const StationCollider& collider : station.colliders) {
        const Vec2 center = station.world_point(collider.local_center);

        if ((asteroid.body.position - center).length()
            <= asteroid.radius + collider.radius) {
            return true;
        }
    }

    for (const FlightRead& ship : spacecraft_list) {
        if (!ship.physically_present_in(station.current_system_id) || !ship.docking || ship.docking->station_id != station.id) {
            continue;
        }

        for (const CircleCollider& collider : ship.colliders) {
            const sim::Vec2 center = ship.world_point(collider.local_center);

            if ((asteroid.body.position - center).length()
                <= asteroid.radius + collider.radius) {
                return true;
            }
        }
    }

    return false;
}

// Проверяем именно твёрдый объём в позе выхода: щиты и широкие радиусы станции не препятствия.
bool Simulation::warp_exit_clear(const FlightRead& ship, const WorldSystem& system, Vec2 exit, double angle,
    const ArrivalIndex* arrivals) const {
    if (!std::isfinite(exit.x) || !std::isfinite(exit.y) || !std::isfinite(angle)) return false;
    const auto overlaps = [](Vec2 lhs, double a, Vec2 rhs, double b, bool contact_blocks) {
        const auto sum = a + b;
        const auto delta = (lhs - rhs).length_squared();
        if (!std::isfinite(delta) || !travel::valid_quantity(a) || !travel::valid_quantity(b) ||
            !std::isfinite(sum)) return true;
        return contact_blocks ? delta <= sum * sum : delta < sum * sum;
    };
    // Небесные контакты в интеграторе используют широкий радиус и включают касание.
    const auto origin = exit - rotated(ship.assembly_mass.center, angle);
    for (const auto& body : system.celestial_bodies) {
        if (overlaps(origin, ship.bounding_radius, body.body.position, body.radius, true)) return false;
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
        const auto& world = world_entities();
        for (auto [entity, ballistic, address, motion, mass, shape] :
            world.view<BallisticMotion, Location, Kinematics, AssemblyMass, CollisionShape>()) {
            const auto* local = std::get_if<InSystem>(&address.value);
            if (!local || local->system != system.id) continue;
            const auto* health = world.try_get<Health>(entity);
            if (health && health->hit_points <= 0) continue;
            for (const auto& circle : shape.colliders) {
                const auto point = motion.position + rotated(circle.local_center - mass.center, motion.angle);
                if (overlaps(center, radius, point, circle.radius, false)) return true;
            }
        }
        const auto hits_ship = [&](const SpacecraftRead& other) {
            if (other.id == ship.id || !other.physically_present_in(system.id)) return false;
            if (other.colliders.empty()) {
                if (overlaps(center, radius, other.structural_origin(), other.bounding_radius, false)) return true;
                return false;
            }
            for (const auto& collider : other.colliders) {
                const auto point = other.world_point(collider.local_center);
                if (overlaps(center, radius, point, collider.radius, false)) return true;
            }
            return false;
        };
        if (arrivals) {
            const auto group = arrivals->find(system.id);
            if (group != arrivals->end())
                for (auto other : group->second) if (hits_ship(*other)) return true;
        } else {
            for (const auto& other : spacecraft_list) if (hits_ship(other)) return true;
        }
        return false;
    };
    if (ship.colliders.empty()) return !blocked_hull(origin, ship.bounding_radius);
    for (const auto& collider : ship.colliders) {
        if (blocked_hull(exit + rotated(collider.local_center - ship.assembly_mass.center, angle), collider.radius)) return false;
    }
    return true;
}

// Обрабатывает удары по корпусу станции
void Simulation::resolve_station_structure_collisions() {
    for (const auto& station : std::as_const(station_list)) {
        auto& world = world_entities();
        auto body = WorldRegistry::body<false>(world, world.resolve(station.id));
        for (AsteroidWrite& asteroid : asteroid_list) {
            if (!asteroid.alive
                || asteroid.current_system_id != station.current_system_id
                || !asteroid_hits_station_structure(station, *find_asteroid(asteroid.id))) {
                continue;
            }

            if (asteroid.motion != AsteroidMotion::Static) {
                const Vec2 contact_point = asteroid.body.position;
                const Vec2 relative_momentum = (
                    asteroid.body.velocity
                    - point_velocity(station.body, contact_point)
                ) * asteroid.body.mass;

                const auto host = world.resolve(station.id);
                if (const auto* health = world.try_get<Health>(host)) {
                    const double energy = 0.5 * relative_momentum.length_squared() / asteroid.body.mass;
                    apply_damage(host, energy / health->impact_energy_per_hit_point, contact_point);
                }
                body.apply_impulse_at_point(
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
void Simulation::resolve_celestial_collisions(const ContactRegions& regions) {
    const auto hits_body = [&](
        std::uint32_t system_id,
        const sim::Vec2& previous,
        const sim::Vec2& current,
        double radius
    ) -> const CelestialRead* {
        const WorldSystem* system = find_star_system(system_id);

        if (!system) {
            return nullptr;
        }

        for (const CelestialRead& body : system->celestial_bodies) {

            const auto previous_body_position = body.previous_position;
            const auto current_body_position = body.body.position;
            const auto start = previous - previous_body_position;
            const auto end = current - current_body_position;
            const auto limit = radius + body.radius;
            // Если обе границы шага лежат за одной стороной квадрата, весь отрезок вне круга.
            if ((start.x > limit && end.x > limit) || (start.x < -limit && end.x < -limit) ||
                (start.y > limit && end.y > limit) || (start.y < -limit && end.y < -limit)) continue;
            if (swept_relative_circle_hit(start, end, limit)) {
                return &body;
            }
        }

        return nullptr;
    };

    if (regions.check_bodies) {
        visit_free_hulls(world_entities(), [&](const ContactHull& ship) {
            const auto group = regions.systems.find(ship.system);
            if (!ship.health || group == regions.systems.end() || !group->second.celestial) return;
            if (!hits_body(ship.system, ship.previous_world_point({}), ship.world_point({}), ship.bounding_radius)) return;
            apply_damage(ship.entity, ship.health->maximum_hit_points, ship.body.position);
            push_event(SimulationEventType::CelestialImpact, ship.system, ship.body.position, ship.body.velocity, ship.id);
        });
    }

    // Ракеты и снаряды просто удаляются
    for (MissileWrite& missile : missile_list) {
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

    for (ProjectileWrite& projectile : projectile_list) {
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
    for (AsteroidWrite& asteroid : asteroid_list) {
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
void Simulation::apply_damage(ecs::Entity entity, double damage, const Vec2& impact_position) {
    auto& world = world_entities();
    auto* health = world.try_get<Health>(entity);
    if (!health || health->hit_points <= 0 || !(damage > 0)) return;
    notify_damage(entity);
    health->hit_points = std::max(0.0, health->hit_points - damage);
    if (health->hit_points > 0) return;
    auto writable = write_flight(world.identity_of(entity));
    if (!writable) return;
    auto& ship = *writable;
    // После разрушения выключаем системы корабля
    auto& propulsion = world.get<Propulsion>(entity);
    propulsion.engine_work = false;
    propulsion.assisted_throttle = {};
    for (auto unit : propulsion.engines) {
        auto& engine = world.get<EngineThrust>(unit);
        engine.active = false;
        engine.actual_thrust = 0.0;
        engine.reversing = false;
    }

    ship.docking_assist.reset();
    if (ship.warp_drive.active()) ship.warp_drive = ship.warp_drive.idle_with_settings();
    push_event(
        SimulationEventType::SpacecraftDestroyed,
        ship.current_system_id,
        impact_position,
        ship.body.velocity,
        ship.id
    );
}

} // namespace sim
