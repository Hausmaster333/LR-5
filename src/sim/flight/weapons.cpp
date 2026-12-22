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
void Simulation::update_turret(double time_step, const Spacecraft& ship, const Asteroid* target,
    GunTurret& turret) const {
    turret.has_firing_solution = false;

    if (target) {
        const sim::Vec2 turret_point = ship.body.position
            + sim::rotated(turret.local_position, ship.body.angle);
        const sim::Vec2 turret_velocity = point_velocity(ship.body, turret_point);
        const sim::Vec2 relative_position = target->body.position - turret_point;
        const sim::Vec2 relative_velocity = target->body.velocity - turret_velocity;
        const std::optional<double> flight_time = intercept_time(
            relative_position,
            relative_velocity,
            ship.railgun.muzzle_velocity,
            ship.railgun.projectile_lifetime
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

void Simulation::update_turrets(double time_step, Spacecraft& ship) {
    const Asteroid* target = ship.selected_target ? find_asteroid(*ship.selected_target) : nullptr;
    if (target && target->current_system_id != ship.current_system_id) target = nullptr;
    for (auto& turret : ship.turrets) update_turret(time_step, ship, target, turret);
}

// Обновляет все ракеты
void Simulation::update_missiles(double time_step) {
    // Ракеты продолжают полёт независимо от выбранной системы
    for (Missile& missile : missile_list) {
        if (!missile.alive) {
            continue;
        }

        update_missile(missile, time_step);
    }
}

static void update_missile_mass_properties(Missile& missile) {
    missile.body.mass = missile.total_mass();
    missile.body.inertia = std::max(1.0, 0.5 * missile.body.mass *
        missile.collision_radius * missile.collision_radius);
}

// Обновляет одну ракету
void Simulation::update_missile(Missile& missile, double time_step) {
    // Сохраняем начало отрезка движения для проверки попаданий
    missile.age += time_step;
    missile.previous_position = missile.body.position;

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
        missile.fuel_mass = std::max(
            0.0,
            missile.fuel_mass - full_flow * thrust_scale * time_step
        );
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
    if (missile.actual_thrust > 0.0) update_missile_mass_properties(missile);
}

// Вычисляет управление ракетой
double Simulation::guidance_throttle(
    Missile& missile,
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
    const Asteroid* target = missile.target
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
    for (Projectile& projectile : projectile_list) {
        if (!projectile.alive) {
            continue;
        }

        projectile.age += time_step;
        projectile.previous_position = projectile.body.position;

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
    if (!has_entity_ids(next_entity_id)) {
        return {false, {}, {}, "Диапазон идентификаторов объектов исчерпан"};
    }
    Spacecraft& ship = active_spacecraft_mutable();

    if (!ship.supports_weapon(type)) {
        return {false, {}, {}, "Оружие недоступно на этом корабле"};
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

// Запускает ракету
FireResult Simulation::fire_missile(Spacecraft& ship, MissileType type) {
    // Сначала проверяем состояние корабля и пусковой установки
    if (!ship.alive()) {
        return {false, {}, {}, "Корабль уничтожен"};
    }

    if (ship.warp_drive.active()) {
        return {false, {}, {}, "Оружие недоступно во время варп-прыжка"};
    }

    if (ship.docked()) {
        return {false, {}, {}, "Перед запуском отстыкуйтесь"};
    }

    if (ship.weapon_cooldown > 0.0) {
        return {false, {}, {}, "Пусковая установка перезаряжается"};
    }

    // Выбираем характеристики и проверяем боезапас
    const MissileSpecification& specification = type == MissileType::Standard
        ? ship.standard_missile
        : ship.homing_missile;

    if (type == MissileType::Standard && ship.standard_ammo <= 0) {
        return {false, {}, {}, "Нет обычных ракет"};
    }

    if (type == MissileType::Homing) {
        if (ship.homing_ammo <= 0) {
            return {false, {}, {}, "Нет самонаводящихся ракет"};
        }

        const Asteroid* target = ship.selected_target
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

    // Создаем ракету в выбранной шахте корабля
    Missile missile;
    auto reserved = next_entity_id;
    missile.id = claim_entity_id(reserved);
    missile.owner_ship_id = ship.id;
    missile.current_system_id = ship.current_system_id;
    missile.type = type;

    double hatch_offset = 0.0;

    if (ship.spacecraft_class == SpacecraftClass::MediumCruiser) {
        hatch_offset = ship.next_missile_hatch == 0 ? 12.0 : -12.0;
    } else if (ship.spacecraft_class == SpacecraftClass::HeavyBattleship) {
        hatch_offset = ship.next_missile_hatch == 0 ? 55.0 : -55.0;
    }

    // Ракета наследует положение, скорость и направление корабля
    missile.body.position = ship.body.position
        + sim::rotated({0.0, hatch_offset}, ship.body.angle);
    missile.previous_position = missile.body.position;
    missile.body.velocity = point_velocity(ship.body, missile.body.position);
    missile.body.angle = ship.body.angle;
    missile.dry_mass = specification.dry_mass();
    missile.fuel_mass = specification.fuel_mass;
    missile.initial_fuel_mass = specification.fuel_mass;
    missile.maximum_thrust = specification.maximum_thrust;
    missile.specific_impulse = specification.specific_impulse;
    missile.collision_radius = specification.collision_radius;
    missile.seeker_range = specification.seeker_range;
    missile.turn_rate = specification.turn_rate;
    missile.lifetime = specification.lifetime;
    missile.heavy_sprite = specification.heavy_sprite;
    update_missile_mass_properties(missile);

    // Самонаводящейся ракете передаем выбранную цель
    if (type == MissileType::Standard) {
        missile.guidance_state = GuidanceState::None;
    } else {
        missile.target = ship.selected_target;
        missile.guidance_state = GuidanceState::Tracking;
    }

    missile_list.push_back(missile);
    next_entity_id = reserved;
    if (type == MissileType::Standard) --ship.standard_ammo;
    else --ship.homing_ammo;
    if (ship.spacecraft_class != SpacecraftClass::Interceptor) {
        ship.next_missile_hatch = ship.next_missile_hatch == 0 ? 1 : 0;
    }
    ship.update_mass_properties();
    ship.weapon_cooldown = ship.spacecraft_class == SpacecraftClass::HeavyBattleship
        ? 0.8
        : ship.spacecraft_class == SpacecraftClass::MediumCruiser
            ? 0.35
            : 0.55;

    return {true, missile.id, {}, {}};
}

// Стреляет из рельсотрона
FireResult Simulation::fire_railgun(Spacecraft& ship) {
    // Проверяем корабль, боезапас и выбранную цель
    if (!ship.alive()) {
        return {false, {}, {}, "Корабль уничтожен"};
    }

    if (ship.warp_drive.active()) {
        return {false, {}, {}, "Оружие недоступно во время варп-прыжка"};
    }

    if (ship.docked()) {
        return {false, {}, {}, "Перед выстрелом отстыкуйтесь"};
    }

    if (ship.railgun_ammo <= 0) {
        return {false, {}, {}, "Нет снарядов"};
    }

    const Asteroid* target = ship.selected_target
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
        const std::size_t index = (ship.next_turret + offset) % ship.turrets.size();
        auto turret = ship.turrets[index];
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
    const sim::Vec2 turret_point = ship.body.position
        + sim::rotated(selected_turret->local_position, ship.body.angle);

    Projectile projectile;
    auto reserved = next_entity_id;
    projectile.id = claim_entity_id(reserved);
    projectile.owner_ship_id = ship.id;
    projectile.current_system_id = ship.current_system_id;
    projectile.body.position = turret_point + direction * 12.0;
    projectile.previous_position = projectile.body.position;
    projectile.body.velocity = point_velocity(ship.body, turret_point)
        + direction * ship.railgun.muzzle_velocity;
    projectile.body.angle = world_angle;
    projectile.body.mass = ship.railgun.projectile_mass;
    projectile.body.inertia = 0.5 * projectile.body.mass
        * ship.railgun.projectile_radius * ship.railgun.projectile_radius;
    projectile.radius = ship.railgun.projectile_radius;
    projectile.lifetime = ship.railgun.projectile_lifetime;
    projectile_list.push_back(projectile);

    next_entity_id = reserved;
    update_turrets(0.0, ship);
    ship.next_turret = (selected_index + 1) % ship.turrets.size();
    --ship.railgun_ammo;
    ship.update_mass_properties();

    // Отдача прикладывается в реальной точке башни
    const sim::Vec2 impulse = -direction * (
        ship.railgun.projectile_mass * ship.railgun.muzzle_velocity
    );

    ship.body.apply_impulse_at_point(impulse, turret_point);
    ship.turrets[selected_index].reload_timer = ship.railgun.reload_time;
    ship.turrets[selected_index].muzzle_flash_timer = 0.08;

    return {true, {}, projectile.id, {}};
}

} // namespace sim
