#include "app/CameraController.hpp"
#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <optional>
#include <string>

namespace {

int failure_count = 0;

// Печатает результат проверки
void check(bool condition, const std::string& message) {
    if (condition) {
        std::cout << "[OK]   " << message << '\n';
        return;
    }

    std::cerr << "[FAIL] " << message << '\n';
    failure_count++;
}

// Сравнивает числа с допуском
bool near(double left, double right, double relative_tolerance = 1e-9) {
    const double scale = std::max({1.0, std::abs(left), std::abs(right)});
    return std::abs(left - right) <= relative_tolerance * scale;
}

// Выбирает корабль нужного класса
sim::Spacecraft& select_spacecraft(
    sim::Simulation& simulation,
    sim::SpacecraftClass spacecraft_class
) {
    for (int attempt = 0; attempt < 3; attempt++) {
        if (simulation.active_spacecraft().spacecraft_class == spacecraft_class) {
            return simulation.active_spacecraft();
        }

        simulation.cycle_active_spacecraft();
    }

    return simulation.active_spacecraft();
}

// Отстыковывает активный корабль
void undock_active_spacecraft(sim::Simulation& simulation) {
    if (simulation.active_spacecraft().docked()) {
        const sim::DockingResult result = simulation.try_toggle_docking();
        check(result.success && !result.docked, "корабль отстыковывается");
    }
}

// Вычисляет гравитацию Сатурна
sim::Vec2 central_gravity(const sim::Vec2& position) {
    const double radius_squared = position.length_squared();
    const double acceleration = sim::constants::gravitational_constant
        * sim::constants::saturn_mass / radius_squared;

    return -position.normalized() * acceleration;
}

struct OrbitSample {
    sim::RigidBody2D body;
    double initial_energy{0.0};
    double final_energy{0.0};
    double minimum_radius{0.0};
    double maximum_radius{0.0};
};

// Рассчитывает контрольную орбиту
OrbitSample integrate_test_orbit(double speed_factor, double duration) {
    const double radius = sim::constants::pan_orbital_radius;
    const double circular_speed = std::sqrt(
        sim::constants::gravitational_constant * sim::constants::saturn_mass / radius
    );
    const double time_step = 10.0;

    OrbitSample result;
    result.body.mass = 1.0;
    result.body.inertia = 1.0;
    result.body.position = {radius, 0.0};
    result.body.velocity = {0.0, circular_speed * speed_factor};
    result.minimum_radius = radius;
    result.maximum_radius = radius;
    result.initial_energy = 0.5 * result.body.velocity.length_squared()
        - sim::constants::gravitational_constant * sim::constants::saturn_mass / radius;

    const int step_count = static_cast<int>(std::ceil(duration / time_step));

    for (int step = 0; step < step_count; step++) {
        const sim::Vec2 gravity_before = central_gravity(result.body.position);

        // Повторно считаем гравитацию в конце шага
        const sim::Vec2 predicted_position = result.body.position
            + result.body.velocity * time_step
            + gravity_before * (0.5 * time_step * time_step);
        const sim::Vec2 gravity_after = central_gravity(predicted_position);

        result.body.clear_accumulators();
        result.body.integrate_velocity_verlet(
            time_step,
            gravity_before,
            gravity_after
        );

        const double current_radius = result.body.position.length();
        result.minimum_radius = std::min(result.minimum_radius, current_radius);
        result.maximum_radius = std::max(result.maximum_radius, current_radius);
    }

    result.final_energy = 0.5 * result.body.velocity.length_squared()
        - sim::constants::gravitational_constant * sim::constants::saturn_mass
            / result.body.position.length();
    return result;
}

// Возвращает период орбиты Пана
double circular_period() {
    const double radius = sim::constants::pan_orbital_radius;
    const double parameter = sim::constants::gravitational_constant
        * sim::constants::saturn_mass;
    return 2.0 * sim::constants::pi * std::sqrt(radius * radius * radius / parameter);
}

// Проверяет разные орбиты Velocity Verlet
void test_velocity_verlet_orbits() {
    const double period = circular_period();
    const OrbitSample circular = integrate_test_orbit(1.0, period);
    const double radius = sim::constants::pan_orbital_radius;

    check(
        (circular.body.position - sim::Vec2{radius, 0.0}).length() / radius < 2.0e-3,
        "Velocity Verlet замыкает круговую орбиту за один период"
    );
    check(
        (circular.maximum_radius - circular.minimum_radius) / radius < 2.0e-5,
        "радиус круговой орбиты не дрейфует"
    );
    check(
        std::abs((circular.final_energy - circular.initial_energy)
            / circular.initial_energy) < 2.0e-7,
        "удельная орбитальная энергия сохраняется"
    );

    const OrbitSample slow = integrate_test_orbit(0.85, period * 0.30);
    const OrbitSample fast = integrate_test_orbit(1.10, period * 0.30);
    check(slow.minimum_radius < radius * 0.90,
          "недостаточная скорость создаёт эллипс с меньшим перицентром");
    check(fast.maximum_radius > radius * 1.08,
          "избыток скорости поднимает апоцентр");
}

// Проверяет движение Сатурна и Пана
void test_pan_motion_and_fixed_time_warp() {
    sim::Simulation simulation(42);
    const sim::Vec2 initial_pan = simulation.gravity_sources_value()[1].position;
    simulation.step(100.0, {});
    const sim::Vec2 final_pan = simulation.gravity_sources_value()[1].position;

    check((final_pan - initial_pan).length() > 1'000.0,
          "Пан физически движется вокруг Сатурна");
    const sim::Vec2 final_saturn = simulation.gravity_sources_value()[0].position;
    check(near(
        (final_pan - final_saturn).length(),
        sim::constants::pan_orbital_radius,
        1e-12
    ), "расстояние между Сатурном и Паном сохраняется");
    check(final_saturn.length() > 0.0,
          "Сатурн совершает барицентрическое движение двухтельной системы");

    sim::Simulation warp_one(7);
    sim::Simulation warp_hundred(7);

    for (int step = 0; step < 240; step++) {
        warp_one.step(sim::constants::fixed_time_step, {});
    }

    for (int frame = 0; frame < 2; frame++) {
        for (int substep = 0; substep < 120; substep++) {
            warp_hundred.step(sim::constants::fixed_time_step, {});
        }
    }

    check(
        (warp_one.station().body.position - warp_hundred.station().body.position).length()
            < 1e-9,
        "1x и 100x дают одинаковый результат при одинаковых физических шагах"
    );
}

// Проверяет коррекцию орбиты станции
void test_stationkeeping_and_undocked_ship() {
    sim::Simulation enabled(42);
    sim::Simulation disabled(42);
    undock_active_spacecraft(enabled);
    undock_active_spacecraft(disabled);
    disabled.toggle_stationkeeping();

    for (int step = 0; step < 120; step++) {
        enabled.step(sim::constants::fixed_time_step, {});
        disabled.step(sim::constants::fixed_time_step, {});
    }

    check(
        (enabled.active_spacecraft().body.position
            - disabled.active_spacecraft().body.position).length() < 1e-7,
        "stationkeeping не действует на отстыкованный корабль"
    );

    sim::Simulation correction(42);
    correction.station().body.position.x += 1'000.0;
    const double fuel_before = correction.station().stationkeeping_fuel_mass;
    correction.step(sim::constants::fixed_time_step, {});

    check(correction.station_telemetry_value().stationkeeping_state
              == sim::StationkeepingState::Correcting,
          "коррекция включается за пределами мёртвой зоны");
    check(correction.station().stationkeeping_fuel_mass < fuel_before,
          "реальная тяга stationkeeping расходует топливо");

    sim::Simulation attitude(42);
    attitude.station().body.angle = 0.20;
    const double attitude_fuel_before = attitude.station()
        .stationkeeping_fuel_mass;
    attitude.step(sim::constants::fixed_time_step, {});

    check(attitude.station_telemetry_value().attitude_control_torque < 0.0
              && attitude.station().body.angular_velocity < 0.0,
          "система ориентации создаёт ограниченный момент против поворота");
    check(attitude.station_telemetry_value().attitude_control_mass_flow > 0.0
              && attitude.station().stationkeeping_fuel_mass < attitude_fuel_before,
          "стабилизация ориентации расходует реальное станционное топливо");
}

// Проверяет физику стыковки
void test_docking_and_undocking_conservation() {
    sim::Simulation undocking(42);
    undocking.toggle_stationkeeping();
    const double total_mass_before = undocking.station().body.mass;
    const sim::Vec2 momentum_before = undocking.station().body.velocity
        * total_mass_before;
    sim::Spacecraft& ship = undocking.active_spacecraft();
    const sim::DockingResult result = undocking.try_toggle_docking();
    const double total_mass_after = undocking.station().body.mass + ship.total_mass();
    const sim::Vec2 momentum_after = undocking.station().body.velocity
        * undocking.station().body.mass + ship.body.velocity * ship.total_mass();

    check(result.success && near(total_mass_before, total_mass_after, 1e-12),
          "отстыковка сохраняет массу");
    check((momentum_after - momentum_before).length()
              / std::max(1.0, momentum_before.length()) < 1e-12,
          "разделительный импульс сохраняет линейный импульс");

    sim::DockingPort& port = undocking.station().ports[2];
    const sim::Vec2 port_position = undocking.station().world_point(
        port.local_position
    );
    const sim::Vec2 port_normal = undocking.station().world_direction(
        port.outward_normal
    );

    ship.body.angle = std::atan2(port_normal.y, port_normal.x);
    ship.body.position = port_position + port_normal * (ship.length * 0.5);
    ship.previous_position = ship.body.position;
    ship.body.velocity = undocking.station().body.velocity
        + sim::perpendicular(ship.body.position - undocking.station().body.position)
            * undocking.station().body.angular_velocity;
    ship.body.angular_velocity = undocking.station().body.angular_velocity
        + 3.0 * sim::constants::pi / 180.0;

    check(!undocking.docking_solution().can_dock,
          "финальная защёлка блокируется при лишней угловой скорости");

    ship.body.angular_velocity = undocking.station().body.angular_velocity;

    const double mass_before_docking = undocking.station().body.mass
        + ship.total_mass();
    const sim::Vec2 momentum_before_docking = undocking.station().body.velocity
        * undocking.station().body.mass + ship.body.velocity * ship.total_mass();
    const double angular_momentum_before_docking = undocking.station().body.inertia
        * undocking.station().body.angular_velocity
        + cross(
            undocking.station().body.position,
            undocking.station().body.velocity * undocking.station().body.mass
        )
        + ship.body.inertia * ship.body.angular_velocity
        + cross(ship.body.position, ship.body.velocity * ship.total_mass());
    const sim::DockingResult docking_result = undocking.try_toggle_docking();
    const sim::Vec2 momentum_after_docking = undocking.station().body.velocity
        * undocking.station().body.mass;
    const double angular_momentum_after_docking = undocking.station().body.inertia
        * undocking.station().body.angular_velocity
        + cross(
            undocking.station().body.position,
            undocking.station().body.velocity * undocking.station().body.mass
        );

    check(docking_result.success && docking_result.docked
              && near(undocking.station().body.mass, mass_before_docking, 1e-12),
          "стыковка сохраняет массу комплекса");
    check((momentum_after_docking - momentum_before_docking).length()
              / std::max(1.0, momentum_before_docking.length()) < 1e-12,
          "стыковка сохраняет линейный импульс");
    check(near(
        angular_momentum_after_docking,
        angular_momentum_before_docking,
        1e-10
    ), "стыковка сохраняет угловой импульс");
}

// Проверяет центр масс с линкором
void test_station_center_of_mass() {
    sim::Simulation simulation(42);
    const double offset_with_battleship = simulation.station()
        .center_of_mass_offset.length();
    select_spacecraft(simulation, sim::SpacecraftClass::HeavyBattleship);
    const sim::DockingResult result = simulation.try_toggle_docking();
    const double offset_without_battleship = simulation.station()
        .center_of_mass_offset.length();

    check(result.success && offset_with_battleship > 50.0,
          "линкор заметно смещает общий центр масс комплекса");
    check(offset_without_battleship < offset_with_battleship,
          "после отстыковки центр масс возвращается к станции");
}

// Проверяет безопасную отстыковку
void test_undocking_geometry_and_station_rotation() {
    sim::Simulation simulation(42);
    sim::Spacecraft& cruiser = select_spacecraft(
        simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    const sim::Vec2 cruiser_position_before = cruiser.body.position;
    const sim::Vec2 structural_origin_before = simulation.station().structural_origin();
    const double station_angle_before = simulation.station().body.angle;
    const sim::DockingPort& port = simulation.station().ports[7];
    const sim::Vec2 outward_normal = simulation.station().world_direction(
        port.outward_normal
    );

    const std::uint32_t interceptor_id = simulation.spacecrafts()[0].id;
    const std::uint32_t battleship_id = simulation.spacecrafts()[2].id;
    const sim::Vec2 interceptor_position_before = simulation.find_spacecraft(
        interceptor_id
    )->body.position;
    const sim::Vec2 battleship_position_before = simulation.find_spacecraft(
        battleship_id
    )->body.position;

    const sim::DockingResult result = simulation.try_toggle_docking();
    const sim::Vec2 separation = cruiser.body.position - cruiser_position_before;

    check(result.success && dot(separation, outward_normal) > 1.9
              && std::abs(cross(separation, outward_normal)) < 1e-9,
          "крейсер при отстыковке смещается только наружу по нормали порта");
    check((simulation.station().structural_origin() - structural_origin_before).length()
              < 1e-7,
          "конструктивный центр станции не телепортируется при отстыковке");
    check((simulation.find_spacecraft(interceptor_id)->body.position
              - interceptor_position_before).length() < 1e-7
              && (simulation.find_spacecraft(battleship_id)->body.position
              - battleship_position_before).length() < 1e-7,
          "оставшиеся пристыкованные корабли не меняют положение скачком");
    check(std::abs(sim::normalize_angle(
              simulation.station().body.angle - station_angle_before
          )) < 1e-12
              && std::abs(simulation.station().body.angular_velocity) < 1e-3,
          "отстыковка не создаёт искусственную сильную раскрутку станции");

    sim::Simulation battleship_undocking(42);
    sim::Spacecraft& battleship = select_spacecraft(
        battleship_undocking,
        sim::SpacecraftClass::HeavyBattleship
    );
    const std::uint32_t cruiser_id = battleship_undocking.spacecrafts()[1].id;
    const sim::Vec2 docked_cruiser_before = battleship_undocking.find_spacecraft(
        cruiser_id
    )->body.position;
    const sim::DockingResult battleship_result = battleship_undocking
        .try_toggle_docking();

    check(battleship_result.success && !battleship.docked()
              && (battleship_undocking.find_spacecraft(cruiser_id)->body.position
              - docked_cruiser_before).length() < 1e-7,
          "крейсер не телепортируется на место отстыкованного линкора");
}

// Запускает сценарий мягкого захвата
bool run_soft_capture_case(
    sim::SpacecraftClass spacecraft_class,
    std::size_t port_id,
    double maximum_time
) {
    sim::Simulation simulation(42);
    sim::Spacecraft& ship = select_spacecraft(simulation, spacecraft_class);
    undock_active_spacecraft(simulation);
    simulation.asteroids().clear();

    const sim::DockingPort& port = simulation.station().ports[port_id];
    const sim::Vec2 port_position = simulation.station().world_point(
        port.local_position
    );
    const sim::Vec2 normal = simulation.station().world_direction(
        port.outward_normal
    );
    const double target_angle = std::atan2(normal.y, normal.x);
    const sim::Vec2 desired_stern = port_position + normal * 150.0;

    ship.body.angle = target_angle + 30.0 * sim::constants::pi / 180.0;
    ship.body.angular_velocity = simulation.station().body.angular_velocity;
    ship.body.position = desired_stern + sim::rotated(
        {ship.length * 0.5, 0.0},
        ship.body.angle
    );
    ship.previous_position = ship.body.position;

    const sim::Vec2 desired_stern_velocity = simulation.station().body.velocity
        + sim::perpendicular(desired_stern - simulation.station().body.position)
            * simulation.station().body.angular_velocity
        - normal * 8.0;
    ship.body.velocity = desired_stern_velocity
        - sim::perpendicular(desired_stern - ship.body.position)
            * ship.body.angular_velocity;

    const sim::DockingResult capture = simulation.try_toggle_docking();

    if (!capture.success || !capture.assisting) {
        return false;
    }

    const int maximum_steps = static_cast<int>(
        maximum_time / sim::constants::fixed_time_step
    );

    for (int step = 0; step < maximum_steps && !ship.docked(); step++) {
        simulation.step(sim::constants::fixed_time_step, {});
    }

    const bool success = ship.docked() && ship.docked_port == port_id
        && simulation.station().ports[port_id].occupied_ship == ship.id;

    if (!success) {
        const sim::DockingSolution solution = simulation.docking_solution();
        const sim::Vec2 final_port_position = simulation.station().world_point(
            simulation.station().ports[port_id].local_position
        );
        const sim::Vec2 final_normal = simulation.station().world_direction(
            simulation.station().ports[port_id].outward_normal
        );
        const sim::Vec2 center_error = final_port_position
            + final_normal * (ship.length * 0.5) - ship.body.position;
        std::cerr << "Soft capture diagnostics: class="
                  << static_cast<int>(spacecraft_class)
                  << " port=" << port_id
                  << " assist=" << ship.docking_assist_port.has_value()
                  << " distance=" << solution.distance
                  << " speed=" << solution.relative_speed
                  << " omega=" << solution.relative_angular_speed
                  << " angle=" << solution.orientation_error
                  << " center_error=" << center_error.length()
                  << " hp=" << ship.hit_points << '\n';
    }

    return success;
}

// Проверяет мягкий захват и смену корабля
void test_soft_capture_and_tab_isolation() {
    check(run_soft_capture_case(
              sim::SpacecraftClass::MediumCruiser,
              7,
              45.0
          ), "мягкий захват доводит средний крейсер до порта ID 7");
    check(run_soft_capture_case(
              sim::SpacecraftClass::HeavyBattleship,
              9,
              60.0
          ), "мягкий захват доводит линкор до порта H-1");

    sim::Simulation simulation(42);
    sim::Spacecraft& cruiser = select_spacecraft(
        simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(simulation);
    simulation.asteroids().clear();

    const sim::DockingPort& cruiser_port = simulation.station().ports[7];
    const sim::Vec2 cruiser_port_position = simulation.station().world_point(
        cruiser_port.local_position
    );
    const sim::Vec2 cruiser_normal = simulation.station().world_direction(
        cruiser_port.outward_normal
    );
    cruiser.body.angle = std::atan2(cruiser_normal.y, cruiser_normal.x);
    cruiser.body.position = cruiser_port_position
        + cruiser_normal * (cruiser.length * 0.5 + 100.0);
    cruiser.previous_position = cruiser.body.position;
    cruiser.body.velocity = simulation.station().body.velocity;
    cruiser.body.angular_velocity = simulation.station().body.angular_velocity;

    const sim::DockingResult cruiser_capture = simulation.try_toggle_docking();
    simulation.cycle_active_spacecraft();
    sim::Spacecraft& battleship = simulation.active_spacecraft();
    const sim::DockingResult battleship_undock = simulation.try_toggle_docking();

    simulation.step(sim::constants::fixed_time_step, {});

    const bool cruiser_uses_own_port = cruiser.docking_assist_port == 7
        || cruiser.docked_port == 7;
    const bool port_nine_is_not_cruiser = simulation.station().ports[9]
        .occupied_ship != cruiser.id;

    check(cruiser_capture.assisting && battleship_undock.success
              && !battleship.docked() && cruiser_uses_own_port
              && port_nine_is_not_cruiser,
          "F + Tab не подменяет стыковочное решение одного корабля другим");
}

// Создает астероид для теста упреждения
sim::Asteroid make_railgun_target(
    const sim::Spacecraft& ship,
    std::uint32_t id,
    const sim::Vec2& relative_position,
    const sim::Vec2& relative_velocity
) {
    sim::Asteroid asteroid;
    asteroid.id = id;
    asteroid.motion = sim::AsteroidMotion::Inertial;
    asteroid.radius = 12.0;
    asteroid.density = 1'500.0;
    asteroid.body.mass = 4.0 / 3.0 * sim::constants::pi
        * std::pow(asteroid.radius, 3.0) * asteroid.density;
    asteroid.body.inertia = 0.4 * asteroid.body.mass
        * asteroid.radius * asteroid.radius;
    asteroid.body.position = ship.body.position + relative_position;
    asteroid.previous_position = asteroid.body.position;
    asteroid.body.velocity = ship.body.velocity + relative_velocity;
    return asteroid;
}

// Проверяет наведение рельсотрона
void test_railgun_relative_guidance() {
    sim::Simulation simulation(42);
    sim::Spacecraft& cruiser = select_spacecraft(
        simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(simulation);
    simulation.asteroids().clear();
    cruiser.body.position += {20'000.0, 0.0};
    cruiser.previous_position = cruiser.body.position;
    cruiser.body.angle = 0.0;

    simulation.asteroids().push_back(make_railgun_target(
        cruiser,
        70'001,
        {5'000.0, 1'000.0},
        {0.0, 0.0}
    ));
    simulation.select_target(70'001);
    simulation.step(sim::constants::fixed_time_step, {});

    const double expected_angle = std::atan2(1'000.0, 5'000.0);
    bool correct_desired_angle = true;

    for (const sim::GunTurret& turret : cruiser.turrets) {
        correct_desired_angle = correct_desired_angle
            && std::abs(sim::normalize_angle(
                turret.desired_local_angle - expected_angle
            )) < 0.02;
    }

    check(correct_desired_angle,
          "рельсотроны используют относительную, а не абсолютную скорость цели");

    sim::Simulation immediate_fire(42);
    sim::Spacecraft& second_cruiser = select_spacecraft(
        immediate_fire,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(immediate_fire);
    immediate_fire.asteroids().clear();
    second_cruiser.body.position += {20'000.0, 0.0};
    second_cruiser.previous_position = second_cruiser.body.position;
    second_cruiser.body.angle = 0.0;
    immediate_fire.asteroids().push_back(make_railgun_target(
        second_cruiser,
        70'002,
        {4'000.0, 4'000.0},
        {0.0, 0.0}
    ));
    immediate_fire.select_target(70'002);

    const sim::FireResult premature = immediate_fire.try_fire(
        sim::WeaponType::Railgun
    );
    check(!premature.success,
          "рельсотрон не стреляет по старому углу сразу после выбора цели");

    for (int step = 0; step < 120; step++) {
        immediate_fire.step(sim::constants::fixed_time_step, {});
    }

    const sim::FireResult aimed = immediate_fire.try_fire(
        sim::WeaponType::Railgun
    );
    check(aimed.success && aimed.projectile_id.has_value(),
          "после наведения башня стреляет по рассчитанной точке встречи");
}

// Проверяет реверс двигателей
void test_reverse_thrust_for_existing_ships() {
    for (const sim::SpacecraftClass spacecraft_class : {
        sim::SpacecraftClass::Interceptor,
        sim::SpacecraftClass::MediumCruiser
    }) {
        sim::Simulation simulation(42);
        sim::Spacecraft& ship = select_spacecraft(simulation, spacecraft_class);
        undock_active_spacecraft(simulation);

        sim::ControlState controls;
        controls.retro_engine = true;
        simulation.step(sim::constants::fixed_time_step, controls);

        const bool reverse_active = std::all_of(
            ship.engines.begin(),
            ship.engines.end(),
            [](const sim::Engine& engine) {
                return engine.reversing && engine.actual_thrust > 0.0;
            }
        );
        check(reverse_active,
              spacecraft_class == sim::SpacecraftClass::Interceptor
              ? "реверс перехватчика создаёт тягу и состояние для анимации"
              : "реверс крейсера создаёт тягу и состояние для анимации");
    }
}

// Проверяет массу астероидов и щит
void test_asteroid_volume_and_shield() {
    sim::Simulation simulation(42);
    bool valid_mass = true;

    for (const sim::Asteroid& asteroid : simulation.asteroids()) {
        const double expected_mass = 4.0 / 3.0 * sim::constants::pi
            * std::pow(asteroid.radius, 3.0) * asteroid.density;
        const double expected_inertia = 0.4 * expected_mass
            * asteroid.radius * asteroid.radius;

        valid_mass = valid_mass
            && asteroid.density >= 700.0
            && asteroid.density <= 3'000.0
            && near(asteroid.body.mass, expected_mass, 1e-12)
            && near(asteroid.body.inertia, expected_inertia, 1e-12);
    }

    check(valid_mass, "масса и момент инерции астероидов вычисляются по объёму");

    sim::Simulation baseline(42);
    simulation.asteroids().clear();
    baseline.asteroids().clear();
    simulation.station().stationkeeping_enabled = false;
    baseline.station().stationkeeping_enabled = false;
    baseline.station().shield_radius = 0.0;
    simulation.station().colliders.clear();
    baseline.station().colliders.clear();

    sim::Asteroid asteroid;
    asteroid.id = 90'001;
    asteroid.motion = sim::AsteroidMotion::Inertial;
    asteroid.radius = 20.0;
    asteroid.density = 2'000.0;
    asteroid.body.mass = 4.0 / 3.0 * sim::constants::pi
        * std::pow(asteroid.radius, 3.0) * asteroid.density;
    asteroid.body.inertia = 0.4 * asteroid.body.mass
        * asteroid.radius * asteroid.radius;
    asteroid.body.position = simulation.station().structural_origin()
        + sim::Vec2{0.0, 1'000.0};
    asteroid.previous_position = asteroid.body.position;
    asteroid.body.velocity = simulation.station().body.velocity;
    simulation.asteroids().push_back(asteroid);
    baseline.asteroids().push_back(asteroid);

    const sim::Vec2 velocity_before = simulation.asteroids().front().body.velocity;
    simulation.step(sim::constants::fixed_time_step, {});
    baseline.step(sim::constants::fixed_time_step, {});

    const double measured_acceleration = (
        simulation.asteroids().front().body.velocity - velocity_before
    ).length() / sim::constants::fixed_time_step;
    const double local_gravity = simulation.gravity_acceleration_at(
        simulation.asteroids().front().body.position
    ).length();

    check(measured_acceleration <= 15.0 + local_gravity + 0.1,
          "щит ограничивает плавное ускорение астероида значением 15 м/с²");

    const sim::Vec2 station_impulse = (
        simulation.station().body.velocity - baseline.station().body.velocity
    ) * simulation.station().body.mass;
    const sim::Vec2 asteroid_impulse = (
        simulation.asteroids().front().body.velocity
        - baseline.asteroids().front().body.velocity
    ) * simulation.asteroids().front().body.mass;
    const double impulse_scale = std::max(1.0, asteroid_impulse.length());

    check((station_impulse + asteroid_impulse).length() <= impulse_scale * 1.0e-4,
          "щит передаёт станции равный противоположный импульс");
}

// Создает астероид в контакте с кораблем
sim::Asteroid make_impact_asteroid(
    const sim::Spacecraft& ship,
    double radius,
    double density,
    double speed
) {
    const sim::CircleCollider& collider = ship.colliders.back();
    const sim::Vec2 outward = sim::rotated({1.0, 0.0}, ship.body.angle);
    const sim::Vec2 collider_center = ship.body.position
        + sim::rotated(collider.local_center, ship.body.angle);

    sim::Asteroid asteroid;
    asteroid.id = 80'001;
    asteroid.motion = sim::AsteroidMotion::Inertial;
    asteroid.radius = radius;
    asteroid.density = density;
    asteroid.body.mass = 4.0 / 3.0 * sim::constants::pi
        * std::pow(radius, 3.0) * density;
    asteroid.body.inertia = 0.4 * asteroid.body.mass * radius * radius;
    asteroid.body.position = collider_center
        + outward * (collider.radius + radius - 0.5);
    asteroid.previous_position = asteroid.body.position;
    asteroid.body.velocity = ship.body.velocity - outward * speed;
    return asteroid;
}

// Проверяет коллайдеры и прочность кораблей
void test_compound_collision_and_survivability() {
    sim::Simulation light_simulation(42);
    undock_active_spacecraft(light_simulation);
    light_simulation.asteroids().clear();
    sim::Spacecraft& interceptor = light_simulation.active_spacecraft();
    interceptor.body.position += {5'000.0, 0.0};
    interceptor.previous_position = interceptor.body.position;
    light_simulation.asteroids().push_back(
        make_impact_asteroid(interceptor, 10.0, 3'000.0, 400.0)
    );
    const sim::Vec2 interceptor_velocity_before = interceptor.body.velocity;
    light_simulation.step(sim::constants::fixed_time_step, {});
    const double interceptor_delta_velocity = (
        interceptor.body.velocity - interceptor_velocity_before
    ).length();

    sim::Simulation heavy_simulation(42);
    select_spacecraft(heavy_simulation, sim::SpacecraftClass::HeavyBattleship);
    undock_active_spacecraft(heavy_simulation);
    heavy_simulation.asteroids().clear();
    sim::Spacecraft& battleship = heavy_simulation.active_spacecraft();
    battleship.body.position += {5'000.0, 0.0};
    battleship.previous_position = battleship.body.position;
    heavy_simulation.asteroids().push_back(
        make_impact_asteroid(battleship, 10.0, 3'000.0, 400.0)
    );
    const sim::Vec2 battleship_velocity_before = battleship.body.velocity;
    heavy_simulation.step(sim::constants::fixed_time_step, {});
    const double battleship_delta_velocity = (
        battleship.body.velocity - battleship_velocity_before
    ).length();

    check(interceptor.colliders.size() > 1 && battleship.colliders.size() > 1,
          "корабли используют составные локальные коллайдеры");
    check(!interceptor.alive(), "малый перехватчик разрушается от тяжёлого удара");
    check(battleship.alive() && battleship.hit_points < battleship.maximum_hit_points,
          "линкор получает урон, но не погибает от первого астероида");
    check(battleship_delta_velocity < interceptor_delta_velocity,
          "одинаковый астероид слабее изменяет скорость тяжёлого линкора");
}

// Проверяет внецентренный удар и warp
void test_battleship_impact_and_warp_grouping() {
    sim::Simulation initial(42);
    sim::Spacecraft& ship = select_spacecraft(
        initial,
        sim::SpacecraftClass::HeavyBattleship
    );
    undock_active_spacecraft(initial);
    initial.asteroids().clear();

    ship.body.angle = 0.0;
    ship.body.angular_velocity = 0.0;
    ship.body.position += {5'000.0, 0.0};
    ship.previous_position = ship.body.position;
    ship.body.velocity = initial.circular_orbit_velocity_at(ship.body.position);

    const sim::CircleCollider& collider = ship.colliders.back();
    const sim::Vec2 collider_center = ship.body.position + collider.local_center;

    sim::Asteroid asteroid;
    asteroid.id = 80'002;
    asteroid.motion = sim::AsteroidMotion::Inertial;
    asteroid.radius = 10.0;
    asteroid.density = 1'000.0;
    asteroid.body.mass = 4.0 / 3.0 * sim::constants::pi
        * std::pow(asteroid.radius, 3.0) * asteroid.density;
    asteroid.body.inertia = 0.4 * asteroid.body.mass
        * asteroid.radius * asteroid.radius;
    asteroid.body.position = collider_center
        + sim::Vec2{0.0, collider.radius + asteroid.radius - 0.5};
    asteroid.previous_position = asteroid.body.position;
    asteroid.body.velocity = ship.body.velocity + sim::Vec2{0.0, -30.0};
    initial.asteroids().push_back(asteroid);

    sim::Simulation collision = initial;
    sim::Simulation baseline = initial;
    baseline.asteroids().front().radius = 0.0;

    collision.step(sim::constants::fixed_time_step, {});
    baseline.step(sim::constants::fixed_time_step, {});

    const sim::Spacecraft& collided_ship = collision.active_spacecraft();
    const sim::Spacecraft& baseline_ship = baseline.active_spacecraft();
    const sim::Asteroid& collided_asteroid = collision.asteroids().front();
    const sim::Asteroid& baseline_asteroid = baseline.asteroids().front();
    const sim::Vec2 ship_impulse = (
        collided_ship.body.velocity - baseline_ship.body.velocity
    ) * collided_ship.body.mass;
    const sim::Vec2 asteroid_impulse = (
        collided_asteroid.body.velocity - baseline_asteroid.body.velocity
    ) * collided_asteroid.body.mass;
    const double impulse_scale = std::max(1.0, ship_impulse.length());

    check((ship_impulse + asteroid_impulse).length() <= impulse_scale * 1e-6,
          "внецентренный удар сохраняет суммарный линейный импульс");
    check(std::abs(
              collided_ship.body.angular_velocity
                  - baseline_ship.body.angular_velocity
          ) > 1e-8,
          "внецентренный удар сообщает линкору угловую скорость");

    sim::Simulation warp_one = initial;
    sim::Simulation warp_hundred = initial;

    for (int step = 0; step < 240; step++) {
        warp_one.step(sim::constants::fixed_time_step, {});
    }

    for (int frame = 0; frame < 2; frame++) {
        for (int substep = 0; substep < 120; substep++) {
            warp_hundred.step(sim::constants::fixed_time_step, {});
        }
    }

    const sim::RigidBody2D& one_body = warp_one.active_spacecraft().body;
    const sim::RigidBody2D& hundred_body = warp_hundred.active_spacecraft().body;

    check((one_body.position - hundred_body.position).length() < 1e-9
              && (one_body.velocity - hundred_body.velocity).length() < 1e-9
              && std::abs(sim::normalize_angle(one_body.angle - hundred_body.angle)) < 1e-12
              && std::abs(one_body.angular_velocity - hundred_body.angular_velocity) < 1e-12,
          "warp не изменяет столкновение при одинаковых физических шагах");
}

// Проверяет столкновение со статическим астероидом
void test_static_asteroid_release_and_stable_contact() {
    sim::Simulation collision_simulation(42);
    sim::Spacecraft& ship = select_spacecraft(
        collision_simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(collision_simulation);
    collision_simulation.asteroids().clear();

    ship.body.angle = 0.0;
    ship.body.angular_velocity = 0.0;
    ship.body.position += {5'000.0, 0.0};
    ship.previous_position = ship.body.position;
    ship.body.velocity = collision_simulation.circular_orbit_velocity_at(
        ship.body.position
    ) + sim::Vec2{8.0, 0.0};

    const sim::CircleCollider& collider = ship.colliders.back();
    const sim::Vec2 collider_center = ship.body.position + collider.local_center;
    sim::Asteroid asteroid;
    asteroid.id = 81'001;
    asteroid.motion = sim::AsteroidMotion::Static;
    asteroid.radius = 10.0;
    asteroid.density = 2'000.0;
    asteroid.body.mass = 4.0 / 3.0 * sim::constants::pi
        * std::pow(asteroid.radius, 3.0) * asteroid.density;
    asteroid.body.inertia = 0.4 * asteroid.body.mass
        * asteroid.radius * asteroid.radius;
    asteroid.body.position = collider_center
        + sim::Vec2{collider.radius + asteroid.radius - 0.5, 0.0};
    asteroid.previous_position = asteroid.body.position;
    asteroid.body.velocity = collision_simulation.circular_orbit_velocity_at(
        asteroid.body.position
    );
    asteroid.orbital_anchor = asteroid.body.position
        - collision_simulation.gravity_sources_value().front().position;
    asteroid.anchor_time = collision_simulation.time();
    collision_simulation.asteroids().push_back(asteroid);

    sim::Simulation baseline_simulation = collision_simulation;
    baseline_simulation.asteroids().front().radius = 0.0;

    collision_simulation.step(sim::constants::fixed_time_step, {});
    baseline_simulation.step(sim::constants::fixed_time_step, {});

    const sim::Spacecraft& collided_ship = collision_simulation.active_spacecraft();
    const sim::Spacecraft& baseline_ship = baseline_simulation.active_spacecraft();
    const sim::Asteroid& released = collision_simulation.asteroids().front();
    const sim::Asteroid& baseline_asteroid = baseline_simulation.asteroids().front();
    const sim::Vec2 ship_impulse = (
        collided_ship.body.velocity - baseline_ship.body.velocity
    ) * collided_ship.body.mass;
    const sim::Vec2 asteroid_impulse = (
        released.body.velocity - baseline_asteroid.body.velocity
    ) * released.body.mass;
    const double impulse_scale = std::max(1.0, ship_impulse.length());
    const sim::CircleCollider& collided_collider = collided_ship.colliders.back();
    const sim::Vec2 final_collider_center = collided_ship.body.position
        + sim::rotated(collided_collider.local_center, collided_ship.body.angle);
    const double final_separation = (
        final_collider_center - released.body.position
    ).length();

    check(released.motion == sim::AsteroidMotion::Gravitating,
          "статический астероид после удара становится гравитирующим");
    check(ship_impulse.length() > 1.0 && asteroid_impulse.length() > 1.0,
          "корабль и освобождённый астероид получают импульсы");
    check((ship_impulse + asteroid_impulse).length() <= impulse_scale * 1e-6,
          "контакт передаёт равные противоположные импульсы");
    check(final_separation >= collided_collider.radius + released.radius - 1e-5,
          "позиционная коррекция разделяет фактический круг корпуса и астероид");

    const double hit_points_after_impact = collision_simulation
        .active_spacecraft().hit_points;

    for (int step = 0; step < 30; step++) {
        collision_simulation.step(sim::constants::fixed_time_step, {});
    }

    check(near(
              collision_simulation.active_spacecraft().hit_points,
              hit_points_after_impact,
              1e-12
          ), "разделяющийся контакт не наносит повторный урон");
}

// Проверяет отстыковку из вертикального порта
bool undock_medium_from_port_without_jump(std::size_t port_id) {
    sim::Simulation simulation(42);
    sim::Spacecraft& ship = select_spacecraft(
        simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    simulation.asteroids().clear();

    if (port_id != 7) {
        undock_active_spacecraft(simulation);

        const sim::DockingPort& target_port = simulation.station().ports[port_id];
        const sim::Vec2 port_position = simulation.station().world_point(
            target_port.local_position
        );
        const sim::Vec2 normal = simulation.station().world_direction(
            target_port.outward_normal
        );

        ship.body.angle = std::atan2(normal.y, normal.x);
        ship.body.angular_velocity = simulation.station().body.angular_velocity;
        ship.body.position = port_position + normal * (ship.length * 0.5);
        ship.previous_position = ship.body.position;
        ship.body.velocity = simulation.station().body.velocity
            + sim::perpendicular(
                ship.body.position - simulation.station().body.position
            ) * simulation.station().body.angular_velocity;

        const sim::DockingResult docking = simulation.try_toggle_docking();

        if (!docking.success || !docking.docked) {
            return false;
        }
    }

    const double hit_points = ship.hit_points;
    const sim::DockingResult undocking = simulation.try_toggle_docking();

    if (!undocking.success || undocking.docked) {
        return false;
    }

    simulation.step(sim::constants::fixed_time_step, {});

    const sim::DockingPort& port = simulation.station().ports[port_id];
    const sim::Vec2 port_position = simulation.station().world_point(
        port.local_position
    );
    const sim::Vec2 normal = simulation.station().world_direction(
        port.outward_normal
    );
    const sim::Vec2 stern_offset = ship.stern_point() - port_position;
    const double axial_distance = dot(stern_offset, normal);
    const double lateral_distance = std::abs(cross(normal, stern_offset));

    return axial_distance >= 0.0 && axial_distance < 5.0
        && lateral_distance < 0.25
        && near(ship.hit_points, hit_points, 1e-12);
}

// Проверяет доковые коридоры M-2 и M-3
void test_docking_corridor_collision_masks() {
    check(undock_medium_from_port_without_jump(7),
          "крейсер выходит из верхнего дока M-2 без телепортации и урона");
    check(undock_medium_from_port_without_jump(8),
          "крейсер выходит из нижнего дока M-3 без телепортации и урона");

    sim::Simulation outside_simulation(42);
    sim::Spacecraft& outside_ship = select_spacecraft(
        outside_simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(outside_simulation);
    outside_simulation.asteroids().clear();
    outside_ship.body.angle = 0.0;
    outside_ship.body.position = outside_simulation.station().structural_origin();
    outside_ship.previous_position = outside_ship.body.position;
    outside_ship.body.velocity = outside_simulation.station().body.velocity;
    const sim::Vec2 relative_before = outside_ship.body.position
        - outside_simulation.station().structural_origin();

    outside_simulation.step(sim::constants::fixed_time_step, {});

    const sim::Vec2 relative_after = outside_ship.body.position
        - outside_simulation.station().structural_origin();

    check((relative_after - relative_before).length() > 1.0,
          "вне докового коридора коллайдеры станции продолжают выталкивать корабль");

    sim::Simulation occupied_simulation(42);
    sim::Spacecraft& interceptor = occupied_simulation.active_spacecraft();
    undock_active_spacecraft(occupied_simulation);
    occupied_simulation.asteroids().clear();
    const sim::DockingPort& occupied_port = occupied_simulation.station().ports[7];
    const sim::Vec2 occupied_position = occupied_simulation.station().world_point(
        occupied_port.local_position
    );
    const sim::Vec2 occupied_normal = occupied_simulation.station().world_direction(
        occupied_port.outward_normal
    );
    interceptor.body.angle = std::atan2(occupied_normal.y, occupied_normal.x);
    interceptor.body.position = occupied_position + occupied_normal * 10.0;
    interceptor.previous_position = interceptor.body.position;
    interceptor.body.velocity = occupied_simulation.station().body.velocity;
    const double distance_before = (
        interceptor.body.position - occupied_position
    ).length();

    occupied_simulation.step(sim::constants::fixed_time_step, {});

    const double distance_after = (
        interceptor.body.position
            - occupied_simulation.station().world_point(occupied_port.local_position)
    ).length();

    check(distance_after > distance_before + 1.0,
          "занятый другим кораблём порт не отключает станционную коллизию");
}

// Проверяет характеристики линкора
void test_battleship_parameters_and_weapons() {
    sim::Simulation simulation(42);
    sim::Spacecraft& ship = select_spacecraft(
        simulation,
        sim::SpacecraftClass::HeavyBattleship
    );

    check(ship.length == 800.0 && ship.width == 320.0,
          "размер линкора равен 800 x 320 м");
    check(near(ship.dry_mass, 2.2e9) && near(ship.fuel_mass, 1.1e9),
          "масса корпуса и топлива линкора соответствует спецификации");
    check(ship.engines.size() == 5
              && ship.engines[0].maximum_thrust == 300.0e6
              && ship.engines[3].maximum_thrust == 100.0e6,
          "линкор имеет три двигателя 300 МН и два двигателя 100 МН");
    check(ship.turrets.size() == 4 && ship.railgun_ammo == 1'200
              && ship.railgun.projectile_mass == 5'000.0
              && ship.railgun.muzzle_velocity == 6'000.0,
          "четыре рельсотрона используют 1200 снарядов по 5 т");
    check(ship.standard_ammo == 80 && ship.homing_ammo == 48
              && ship.standard_missile.wet_mass == 20'000.0
              && ship.homing_missile.wet_mass == 35'000.0
              && ship.homing_missile.seeker_range == 60'000.0,
          "тяжёлые ракеты и дальность seeker соответствуют спецификации");

    undock_active_spacecraft(simulation);
    const double mass_before = ship.total_mass();
    const sim::FireResult launch = simulation.try_fire(
        sim::WeaponType::StandardMissile
    );
    check(launch.success && launch.missile_id.has_value()
              && near(mass_before - ship.total_mass(), 20'000.0),
          "FireResult возвращает ID и списывает полную массу тяжёлой ракеты");
}

// Проверяет Сатурн и режимы камеры
void test_celestial_collision_and_camera() {
    sim::Simulation simulation(42);
    undock_active_spacecraft(simulation);
    simulation.asteroids().clear();
    sim::Spacecraft& ship = simulation.active_spacecraft();
    ship.body.position = {sim::constants::saturn_mean_radius + 0.1, 0.0};
    ship.previous_position = ship.body.position;
    ship.body.velocity = {-200.0, 0.0};
    simulation.step(sim::constants::fixed_time_step, {});
    check(!ship.alive(), "столкновение с поверхностью Сатурна уничтожает корабль");

    CameraController camera;
    camera.follow_ship({25.0, -10.0});
    check(camera.mode == CameraMode::FollowShip
              && camera.position.x == 25.0,
          "Home-режим возвращает камеру к кораблю");
    camera.follow_station({1'000.0, -2'000.0});
    camera.update_tracked_position(
        {25.0, -10.0},
        std::nullopt,
        sim::Vec2{1'010.0, -1'990.0}
    );
    check(camera.mode == CameraMode::FollowStation
              && (camera.position - sim::Vec2{1'010.0, -1'990.0}).length() < 1e-12,
          "режим O остаётся FollowStation и обновляет положение камеры");
}

// Проверяет начальную сцену
void test_scene_and_names() {
    sim::Simulation simulation(42);
    int static_count = 0;
    int inertial_count = 0;
    int gravitating_count = 0;

    for (const sim::Asteroid& asteroid : simulation.asteroids()) {
        static_count += asteroid.motion == sim::AsteroidMotion::Static;
        inertial_count += asteroid.motion == sim::AsteroidMotion::Inertial;
        gravitating_count += asteroid.motion == sim::AsteroidMotion::Gravitating;
    }

    check(simulation.asteroids().size() == 60
              && static_count == 20
              && inertial_count == 20
              && gravitating_count == 20,
          "начальная сцена содержит 60 астероидов трёх типов");
    check(simulation.gravity_sources_value()[0].name == "Сатурн"
              && simulation.gravity_sources_value()[1].name == "Пан",
          "источники гравитации имеют подписи САТУРН и ПАН");
    check(simulation.station().ports[7].occupied_ship.has_value()
              && simulation.station().ports[9].occupied_ship.has_value(),
          "средний крейсер и линкор начинают на портах ID 7 и ID 9");
}

} // namespace

// Запускает все проверки
int main() {
    test_velocity_verlet_orbits();
    test_pan_motion_and_fixed_time_warp();
    test_stationkeeping_and_undocked_ship();
    test_docking_and_undocking_conservation();
    test_station_center_of_mass();
    test_undocking_geometry_and_station_rotation();
    test_soft_capture_and_tab_isolation();
    test_railgun_relative_guidance();
    test_reverse_thrust_for_existing_ships();
    test_asteroid_volume_and_shield();
    test_compound_collision_and_survivability();
    test_battleship_impact_and_warp_grouping();
    test_static_asteroid_release_and_stable_contact();
    test_docking_corridor_collision_masks();
    test_battleship_parameters_and_weapons();
    test_celestial_collision_and_camera();
    test_scene_and_names();

    if (failure_count == 0) {
        std::cout << "All physics tests passed.\n";
        return 0;
    }

    std::cerr << failure_count << " test(s) failed.\n";
    return 1;
}
