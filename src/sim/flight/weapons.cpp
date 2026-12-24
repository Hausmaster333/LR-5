#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sim {

static std::optional<double> intercept_time(
    const sim::Vec2& relative_position,
    const sim::Vec2& relative_velocity,
    double projectile_speed,
    double maximum_time
) {
    // Составляем квадратное уравнение встречи
    const double quadratic = relative_velocity.length_squared()
        - projectile_speed * projectile_speed;
    const double linear = 2.0 * dot(relative_position, relative_velocity);
    const double constant = relative_position.length_squared();

    if (std::abs(quadratic) <= 1e-12) {
        // Для почти линейного случая решаем простое уравнение
        if (std::abs(linear) <= 1e-12) {
            return std::nullopt;
        }

        const double time = -constant / linear;
        return time > 0.0 && time <= maximum_time
            ? std::optional<double>{time}
            : std::nullopt;
    }

    // Отрицательный дискриминант означает невозможный перехват
    const double discriminant = linear * linear - 4.0 * quadratic * constant;

    if (discriminant < 0.0) {
        return std::nullopt;
    }

    // Берем ближайшее положительное время встречи
    const double root = std::sqrt(discriminant);
    const double first = (-linear - root) / (2.0 * quadratic);
    const double second = (-linear + root) / (2.0 * quadratic);
    double result = std::numeric_limits<double>::max();

    if (first > 0.0) {
        result = first;
    }

    if (second > 0.0) {
        result = std::min(result, second);
    }

    return result <= maximum_time
        ? std::optional<double>{result}
        : std::nullopt;
}

// Вычисляет прицел одной башни с учётом точки крепления.
void Simulation::update_turret(double time_step, const WeaponPlatform& ship, const AsteroidRead* target,
    GunTurret& turret) const {
    turret.has_firing_solution = false;

    if (target) {
        const auto turret_point = ship.world_point(turret.local_position);
        const sim::Vec2 turret_velocity = point_velocity(ship.body, turret_point);
        const sim::Vec2 relative_position = target->body.position - turret_point;
        const sim::Vec2 relative_velocity = target->body.velocity - turret_velocity;
        const std::optional<double> flight_time = intercept_time(
            relative_position,
            relative_velocity,
            ship.weapon_models.railgun.muzzle_velocity,
            ship.weapon_models.railgun.projectile_lifetime
        );
        const sim::Vec2 aim_direction = flight_time
            ? relative_position + relative_velocity * *flight_time
            : relative_position;

        turret.desired_local_angle = sim::normalize_angle(
            angle_of(aim_direction) - ship.body.angle
        );
        turret.has_firing_solution = flight_time.has_value();
    }

    // Поворачиваем башню с ограниченной угловой скоростью
    const double difference = sim::normalize_angle(
        turret.desired_local_angle - turret.local_angle
    );
    const double turn = clamp(
        difference,
        -turret.maximum_turn_rate * time_step,
        turret.maximum_turn_rate * time_step
    );

    turret.local_angle = sim::normalize_angle(turret.local_angle + turn);
    turret.aim_error = std::abs(sim::normalize_angle(
        turret.desired_local_angle - turret.local_angle
    ));
}

void Simulation::update_turrets(double time_step, WeaponPlatform& ship) {
    const AsteroidRead* target = ship.selected_target ? find_asteroid(*ship.selected_target) : nullptr;
    if (target && target->current_system_id != ship.current_system_id) target = nullptr;
    for (auto turret : ship.turrets) {
        auto aim = static_cast<GunTurret>(turret);
        update_turret(time_step, ship, target, aim);
        turret.apply_aim(aim);
    }
}

// Обновляет все ракеты
void Simulation::update_missiles(double time_step) {
    // Ракеты продолжают полёт независимо от выбранной системы
    for (MissileWrite& missile : missile_list) {
        if (!missile.alive) {
            continue;
        }

        update_missile(missile, time_step);
    }
}

// Обновляет одну ракету
void Simulation::update_missile(MissileWrite& missile, double time_step) {
    // Сохраняем начало отрезка движения для проверки попаданий
    missile.age += time_step;
    missile.previous_position = missile.body.position;
    missile.previous_angle = missile.body.angle;

    if (missile.age >= missile.lifetime) {
        missile.alive = false;
        return;
    }

    // Интегратор использует массу на начало шага.
    missile.body.clear_accumulators();

    // Наведение определяет направление и долю тяги
    const sim::Vec2 gravity_before = gravity_acceleration_for_system_at_time(
        missile.current_system_id,
        missile.body.position,
        clock.time()
    );
    const double throttle = guidance_throttle(missile, time_step, gravity_before);
    const double full_flow = missile.mass_flow_at_full_thrust();
    const double thrust_scale = missile.fuel_mass > 0.0 && full_flow > 0.0
        ? std::min(throttle, missile.fuel_mass / (full_flow * time_step))
        : 0.0;
    missile.actual_thrust = missile.maximum_thrust * thrust_scale;

    // Прикладываем тягу вдоль корпуса ракеты
    if (missile.actual_thrust > 0.0) {
        missile.body.apply_force(sim::rotated(
            {missile.actual_thrust, 0.0},
            missile.body.angle
        ));
    }

    // Интегрируем полет с гравитацией в начале и конце шага
    const sim::Vec2 predicted = predicted_position(
        missile.body,
        time_step,
        gravity_before
    );
    const sim::Vec2 gravity_after = gravity_acceleration_for_system_at_time(
        missile.current_system_id,
        predicted,
        clock.time() + time_step
    );

    missile.body.integrate_velocity_verlet(time_step, gravity_before, gravity_after);
    if (missile.actual_thrust > 0.0) {
        auto& world = world_entities();
        consume_fuel(world, world.resolve(missile.id), full_flow * thrust_scale * time_step);
    }
}

// Вычисляет управление ракетой
double Simulation::guidance_throttle(
    MissileWrite& missile,
    double time_step,
    const sim::Vec2& missile_gravity
) {
    // Обычная ракета всегда летит прямо на полной тяге
    if (missile.type == MissileType::Standard) {
        return 1.0;
    }

    if (missile.fuel_mass <= 0.0) {
        missile.target.reset();
        missile.guidance_state = GuidanceState::Ballistic;
        return 0.0;
    }

    if (missile.guidance_state != GuidanceState::Tracking) {
        return 0.0;
    }

    // Потерянная или далекая цель повторно не захватывается
    const AsteroidRead* target = missile.target
        ? find_asteroid(*missile.target)
        : nullptr;

    if (!target
        || target->current_system_id != missile.current_system_id
        || !missile.can_track(target->body.position)) {
        missile.target.reset();
        missile.guidance_state = GuidanceState::Lost;
        return 0.0;
    }

    const sim::Vec2 relative_position = target->body.position - missile.body.position;
    const double distance = relative_position.length();

    if (distance <= 1e-6) {
        return 0.0;
    }

    // Оцениваем оставшееся время до встречи
    const sim::Vec2 relative_velocity = target->body.velocity - missile.body.velocity;
    const double closing_speed = std::max(
        0.0,
        -dot(relative_velocity, relative_position / distance)
    );
    const double maximum_acceleration = missile.maximum_thrust / missile.body.mass;
    double time_to_go = (
        -closing_speed
        + std::sqrt(
            closing_speed * closing_speed
            + 2.0 * maximum_acceleration * distance
        )
    ) / std::max(maximum_acceleration, 1e-9);

    time_to_go = clamp(time_to_go, 0.15, 12.0);

    // Команда гасит относительную скорость и учитывает гравитацию
    const sim::Vec2 intercept_acceleration = 2.0 * (
        relative_position + relative_velocity * time_to_go
    ) / (time_to_go * time_to_go);
    const sim::Vec2 target_acceleration = target->motion == AsteroidMotion::Gravitating
        ? gravity_acceleration_for_system_at_time(
            target->current_system_id,
            target->body.position,
            clock.time()
        )
        : sim::Vec2{};
    const sim::Vec2 command = limited(
        target_acceleration + intercept_acceleration - missile_gravity,
        maximum_acceleration
    );

    if (command.length_squared() <= 1e-12) {
        return 0.0;
    }

    // Сначала поворачиваем корпус к требуемому ускорению
    const double desired_angle = angle_of(command);
    const double difference = sim::normalize_angle(desired_angle - missile.body.angle);
    const double turn = clamp(
        difference,
        -missile.turn_rate * time_step,
        missile.turn_rate * time_step
    );

    missile.body.angle = sim::normalize_angle(missile.body.angle + turn);

    // При большом отклонении уменьшаем тягу
    const double alignment = std::max(
        0.0,
        std::cos(sim::normalize_angle(desired_angle - missile.body.angle))
    );
    return clamp(command.length() / maximum_acceleration, 0.0, 1.0)
        * alignment;
}

// Обновляет снаряды
void Simulation::update_projectiles(double time_step) {
    // Снаряды летят баллистически под действием гравитации
    for (ProjectileWrite& projectile : projectile_list) {
        if (!projectile.alive) {
            continue;
        }

        projectile.age += time_step;
        projectile.previous_position = projectile.body.position;
        projectile.previous_angle = projectile.body.angle;

        if (projectile.age >= projectile.lifetime) {
            projectile.alive = false;
            continue;
        }

        projectile.body.clear_accumulators();

        const sim::Vec2 gravity_before = gravity_acceleration_for_system_at_time(
            projectile.current_system_id,
            projectile.body.position,
            clock.time()
        );
        const sim::Vec2 predicted = predicted_position(
            projectile.body,
            time_step,
            gravity_before
        );
        const sim::Vec2 gravity_after = gravity_acceleration_for_system_at_time(
            projectile.current_system_id,
            predicted,
            clock.time() + time_step
        );

        projectile.body.integrate_velocity_verlet(
            time_step,
            gravity_before,
            gravity_after
        );
    }
}

// Выполняет выстрел выбранного оружия
FireResult Simulation::try_fire(WeaponType type) {
    return try_fire_for(active_spacecraft_id, type);
}

FireResult Simulation::try_fire_for(std::uint32_t actor, WeaponType type) {
    if (!has_entity_ids(next_entity_id)) {
        return {false, {}, {}, "Диапазон идентификаторов объектов исчерпан"};
    }
    const auto entity = world_entities().resolve(actor);
    auto& world = world_entities();
    auto writable = weapon_platform(world, entity);
    if (!writable) return {false, {}, {}, "Нет управления вооружением"};
    auto& ship = *writable;
    if (world.get<Health>(entity).hit_points <= 0) return {false, {}, {}, "Носитель уничтожен"};
    const auto* warp = world.try_get<WarpExecution>(entity);
    const auto& location = world.get<Location>(entity);
    if ((warp && warp->state != WarpState::Idle) || !std::holds_alternative<InSystem>(location.value)) {
        return {false, {}, {}, "Для стрельбы нужен свободный полёт в системе"};
    }
    if (!ship.weapon_models.supports(type, !ship.turrets.empty())) {
        return {false, {}, {}, "Оружие недоступно"};
    }

    // Рельсотрон и ракеты используют разные процедуры выстрела
    if (type == WeaponType::Railgun) {
        return fire_railgun(ship);
    }

    return fire_missile(
        ship,
        type == WeaponType::StandardMissile
            ? MissileType::Standard
            : MissileType::Homing
    );
}

static void separate_ammunition(WeaponPlatform& ship, const RigidBody2D& before, const RigidBody2D& round) {
    ship.assembly.refresh();
    const auto departure_offset = round.position - before.position;
    const auto departure_momentum = (round.velocity - before.velocity) * round.mass;
    const auto remaining_offset = departure_offset * (-round.mass / ship.body.mass);
    const auto remaining_angular_momentum = before.inertia * before.angular_velocity
        - round.inertia * round.angular_velocity - cross(departure_offset - remaining_offset, departure_momentum);
    const auto balanced_position = before.position + remaining_offset;
    ship.previous_position += balanced_position - ship.body.position;
    ship.body.position = balanced_position;
    ship.body.velocity = before.velocity - departure_momentum / ship.body.mass;
    ship.body.angular_velocity = remaining_angular_momentum / ship.body.inertia;
}

// Запускает ракету
FireResult Simulation::fire_missile(WeaponPlatform& ship, MissileType type) {
    auto& world = world_entities();
    const auto root = world.resolve(ship.id);
    const auto* launchers = world.try_get<ModuleIndex<MissileLauncher>>(root);
    if (!launchers) return {false, {}, {}, "Нет пусковой установки"};
    const auto& units = launchers->entities;
    auto selected = static_cast<std::size_t>(ship.controls.next_missile_hatch);
    std::size_t checked = 0;
    while (checked < units.size() && world.get<MissileLauncher>(units[selected]).remaining > 0) {
        selected = (selected + 1) % units.size();
        ++checked;
    }
    if (checked == units.size()) return {false, {}, {}, "Пусковые установки перезаряжаются"};

    if (type == MissileType::Standard && ship.ammo.standard_ammo <= 0) {
        return {false, {}, {}, "Нет обычных ракет"};
    }

    if (type == MissileType::Homing) {
        if (ship.ammo.homing_ammo <= 0) {
            return {false, {}, {}, "Нет самонаводящихся ракет"};
        }

        const AsteroidRead* target = ship.selected_target
            ? find_asteroid(*ship.selected_target)
            : nullptr;

        if (!target || target->current_system_id != ship.current_system_id) {
            return {false, {}, {}, "Сначала выберите цель"};
        }

        if ((target->body.position - ship.body.position).length()
            > ship.target_acquisition_range) {
            return {false, {}, {}, "Цель вне дальности запуска"};
        }
    }

    const auto& mount = world.get<AssemblyAttachment>(units[selected]);
    const auto& launcher = world.get<MissileLauncher>(units[selected]);
    const auto exit = mount.position + rotated(launcher.definition.exit_offset, mount.angle);
    const auto& model = type == MissileType::Standard ? ship.weapon_models.standard_series : ship.weapon_models.homing_series;
    const RigidBody2D before = ship.body;
    const auto position = ship.world_point(exit);
    const auto id = spawn_model(ModelPlacement{*model, 0, ship.current_system_id, position,
        point_velocity(before, position), before.angle + mount.angle, before.angular_velocity, {}, {},
        MunitionPlacement{ship.id, type == MissileType::Homing ? ship.selected_target : std::nullopt}});
    auto& ammo = ship.ammo;
    if (type == MissileType::Standard) --ammo.standard_ammo;
    else --ammo.homing_ammo;
    auto& fired = world.get<MissileLauncher>(units[selected]);
    fired.remaining = fired.definition.reload_time;
    ship.controls.next_missile_hatch = static_cast<int>((selected + 1) % units.size());
    ship.controls.weapon_cooldown = fired.remaining;
    for (auto unit : units) {
        ship.controls.weapon_cooldown = std::min(ship.controls.weapon_cooldown, world.get<MissileLauncher>(unit).remaining);
    }
    separate_ammunition(ship, before, find_missile(id)->body);

    return {true, id, {}, {}};
}

// Стреляет из рельсотрона
FireResult Simulation::fire_railgun(WeaponPlatform& ship) {
    // Проверяем корабль, боезапас и выбранную цель
    if (ship.ammo.railgun_ammo <= 0) {
        return {false, {}, {}, "Нет снарядов"};
    }

    const AsteroidRead* target = ship.selected_target
        ? find_asteroid(*ship.selected_target)
        : nullptr;

    if (!target
        || target->current_system_id != ship.current_system_id
        || ship.turrets.empty()) {
        return {false, {}, {}, "Нет выбранной цели"};
    }

    // Выбор башни не меняет прицел до успешной вставки снаряда.
    std::size_t selected_index = 0;
    std::optional<GunTurret> selected_turret;
    for (std::size_t offset = 0; offset < ship.turrets.size(); ++offset) {
        const std::size_t index = (ship.controls.next_turret + offset) % ship.turrets.size();
        auto turret = static_cast<GunTurret>(ship.turrets[index]);
        update_turret(0.0, ship, target, turret);
        if (turret.has_firing_solution && turret.reload_timer <= 0.0 &&
            turret.aim_error <= 2.0 * constants::pi / 180.0) {
            selected_index = index;
            selected_turret = turret;
            break;
        }
    }

    if (!selected_turret) {
        update_turrets(0.0, ship);
        return {false, {}, {}, "Башни наводятся или перезаряжаются"};
    }

    // Выпускаем снаряд вдоль фактического направления башни
    const double world_angle = ship.body.angle + selected_turret->local_angle;
    const sim::Vec2 direction = sim::rotated({1.0, 0.0}, world_angle);
    const auto position = ship.world_point(selected_turret->local_position) + direction * 12.0;
    const RigidBody2D before = ship.body;
    const auto id = spawn_model(ModelPlacement{*ship.weapon_models.railgun_series, 0, ship.current_system_id,
        position, point_velocity(before, position) + direction * ship.weapon_models.railgun.muzzle_velocity,
        world_angle, before.angular_velocity, {}, {}, MunitionPlacement{ship.id, {}}});
    update_turrets(0.0, ship);
    ship.controls.next_turret = (selected_index + 1) % ship.turrets.size();
    ship.ammo.railgun_ammo -= 1;
    separate_ammunition(ship, before, projectile_list.find(world_entities().resolve(id))->body);
    ship.turrets[selected_index].reload_timer = ship.weapon_models.railgun.reload_time;
    ship.turrets[selected_index].muzzle_flash_timer = 0.08;

    return {true, {}, id, {}};
}

} // namespace sim
