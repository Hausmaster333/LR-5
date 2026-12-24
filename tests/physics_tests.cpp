#include "world_geometry_fixture.hpp"
#include "scenarios/lr5_parameters.hpp"
#include "scenarios/lr5.hpp"
#include "app/camera_controller.hpp"
#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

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

// Ищет систему по имени во всей вселенной
const sim::WorldSystem* find_system_by_name(
    const sim::Simulation& simulation,
    const std::string& name
) {
    for (const sim::WorldGalaxy& galaxy : simulation.universe().galaxies) {
        for (const sim::WorldSystem& system : galaxy.star_systems) {
            if (system.name == name) {
                return &system;
            }
        }
    }

    return nullptr;
}

// Ищет маяк по имени во всей вселенной
const sim::BeaconRead* find_beacon_by_name(
    const sim::Simulation& simulation,
    const std::string& name
) {
    for (const sim::WorldGalaxy& galaxy : simulation.universe().galaxies) {
        for (const sim::WorldSystem& system : galaxy.star_systems) {
            const auto iterator = std::find_if(
                system.navigation_beacons.begin(),
                system.navigation_beacons.end(),
                [&](const sim::BeaconRead& beacon) {
                    return beacon.name == name;
                }
            );

            if (iterator != system.navigation_beacons.end()) {
                return &*iterator;
            }
        }
    }

    return nullptr;
}

// Ищет небесное тело по имени внутри системы
const sim::CelestialRead* find_body_by_name(
    const sim::WorldSystem& system,
    const std::string& name
) {
    const auto iterator = std::find_if(
        system.celestial_bodies.begin(),
        system.celestial_bodies.end(),
        [&](const sim::CelestialRead& body) {
            return body.name == name;
        }
    );

    return iterator == system.celestial_bodies.end() ? nullptr : &*iterator;
}

// Выбирает корабль нужного класса
sim::SpacecraftWrite& select_spacecraft(
    sim::Simulation& simulation,
    sim::SpacecraftClass spacecraft_class
) {
    for (std::size_t attempt = 0; attempt < simulation.spacecrafts().size(); attempt++) {
        if (simulation.active_spacecraft().spacecraft_class == spacecraft_class) {
            return sim::WorldGeometryFixture::active_ship_for_setup(simulation);
        }

        simulation.cycle_active_spacecraft();
    }

    return sim::WorldGeometryFixture::active_ship_for_setup(simulation);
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
        * scenarios::lr5_parameters::saturn_mass / radius_squared;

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
    const double radius = scenarios::lr5_parameters::pan_orbital_radius;
    const double circular_speed = std::sqrt(
        sim::constants::gravitational_constant * scenarios::lr5_parameters::saturn_mass / radius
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
        - sim::constants::gravitational_constant * scenarios::lr5_parameters::saturn_mass / radius;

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
        - sim::constants::gravitational_constant * scenarios::lr5_parameters::saturn_mass
            / result.body.position.length();
    return result;
}

// Возвращает период орбиты Пана
double circular_period() {
    const double radius = scenarios::lr5_parameters::pan_orbital_radius;
    const double parameter = sim::constants::gravitational_constant
        * scenarios::lr5_parameters::saturn_mass;
    return 2.0 * sim::constants::pi * std::sqrt(radius * radius * radius / parameter);
}

// Проверяет разные орбиты Velocity Verlet
void test_velocity_verlet_orbits() {
    const double period = circular_period();
    const OrbitSample circular = integrate_test_orbit(1.0, period);
    const double radius = scenarios::lr5_parameters::pan_orbital_radius;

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

// Проверяет движение Сатурна и Пана и детерминизм step
void test_pan_motion_and_step_determinism() {
    auto simulation = scenarios::make_lr5_simulation(42);
    const sim::Vec2 initial_pan = simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_pan).value().position;
    simulation.step(100.0, {});
    const sim::Vec2 final_pan = simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_pan).value().position;

    check((final_pan - initial_pan).length() > 1'000.0,
          "Пан физически движется вокруг Сатурна");
    const sim::Vec2 final_saturn = simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_saturn).value().position;
    check(near(
        (final_pan - final_saturn).length(),
        scenarios::lr5_parameters::pan_orbital_radius,
        1e-12
    ), "расстояние между Сатурном и Паном сохраняется");
    check(final_saturn.length() > 0.0,
          "Сатурн совершает барицентрическое движение двухтельной системы");

    // Time warp реализован в Application::run как число вызовов step за кадр,
    // у Simulation::step warp-параметра нет. Поэтому здесь честно проверяем
    // детерминизм: одинаковый сид и одинаковые шаги дают одинаковый результат
    auto replay_one = scenarios::make_lr5_simulation(7);
    auto replay_two = scenarios::make_lr5_simulation(7);

    for (int step = 0; step < 240; step++) {
        replay_one.step(sim::constants::fixed_time_step, {});
        replay_two.step(sim::constants::fixed_time_step, {});
    }

    check(
        (scenarios::require_lr5_solar_station(replay_one).body.position - scenarios::require_lr5_solar_station(replay_two).body.position).length()
            < 1e-9,
        "step детерминирован: 240 одинаковых шагов из одного сида совпадают"
    );
}

// Проверяет орбитальную стабильность свободного корабля
// через настоящий Simulation::step на полном орбитальном периоде
void test_orbital_stability_end_to_end() {
    auto simulation = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(simulation);
    sim::WorldGeometryFixture::clear_asteroids(simulation);
    // Отключаем коррекцию станции, чтобы фоновые манёвры не мешали измерению
    simulation.toggle_stationkeeping(scenarios::require_lr5_solar_station(simulation).id);

    sim::SpacecraftWrite& ship = sim::WorldGeometryFixture::active_ship_for_setup(simulation);
    // Круговая орбита над Сатурном, вдали от станции, Пана и колец
    const double orbit_radius = 60.0e6;
    const sim::Vec2 saturn_position = simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_saturn).value().position;
    ship.body.position = saturn_position + sim::Vec2{orbit_radius, 0.0};
    ship.previous_position = ship.body.position;
    ship.body.velocity = simulation.circular_orbit_velocity_at(ship.body.position);
    ship.body.angle = 0.0;
    ship.body.angular_velocity = 0.0;

    // Период по третьему закону Кеплера; один полный период на шаге
    // fixed_time_step (~1.8 млн шагов) - разумный предел времени прогона
    const double gravitational_parameter = sim::constants::gravitational_constant
        * scenarios::lr5_parameters::saturn_mass;
    const double period = 2.0 * sim::constants::pi * std::sqrt(
        orbit_radius * orbit_radius * orbit_radius / gravitational_parameter
    );
    const int step_count = static_cast<int>(
        std::ceil(period / sim::constants::fixed_time_step)
    );

    const sim::OrbitalElements initial_elements = simulation.orbital_elements(ship.body);
    double minimum_radius = orbit_radius;
    double maximum_radius = orbit_radius;

    for (int step = 0; step < step_count; step++) {
        simulation.step(sim::constants::fixed_time_step, {});
        const double current_radius = (
            ship.body.position - simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_saturn).value().position
        ).length();
        minimum_radius = std::min(minimum_radius, current_radius);
        maximum_radius = std::max(maximum_radius, current_radius);
    }

    const sim::OrbitalElements final_elements = simulation.orbital_elements(ship.body);

    check(near(initial_elements.semi_major_axis, orbit_radius, 1e-3),
          "корабль без тяги выведен на круговую орбиту вокруг Сатурна");
    check(ship.alive(),
          "корабль переживает полный орбитальный период без тяги");
    check((maximum_radius - minimum_radius) / orbit_radius < 1.0e-3,
          "реальный Simulation::step удерживает радиус круговой орбиты за период");
    check(near(
        final_elements.specific_energy,
        initial_elements.specific_energy,
        1e-3
    ), "удельная орбитальная энергия сохраняется в полной симуляции");
    check(near(
        final_elements.semi_major_axis,
        initial_elements.semi_major_axis,
        1e-3
    ), "большая полуось не дрейфует за орбитальный период");
}

// Регрессионный тест: toggle_pan_gravity реально отключает гравитацию Пана
// во всех вычислениях (ускорение, доминирующее тело, круговая скорость)
void test_pan_gravity_toggle_regression() {
    auto simulation = scenarios::make_lr5_simulation(42);
    const sim::Vec2 saturn_position = simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_saturn).value().position;
    const sim::Vec2 saturn_velocity = simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_saturn).value().velocity;
    const sim::Vec2 pan_position = simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_pan).value().position;
    // Точка в 50 км от Пана: его вклад в ускорение измерим на фоне Сатурна
    const sim::Vec2 sample = pan_position + sim::Vec2{50'000.0, 0.0};

    const sim::Vec2 gravity_with_pan = simulation.gravity_acceleration_at(sample);

    simulation.toggle_gravity_source(scenarios::lr5_pan);
    check(!simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_pan).value().enabled,
          "toggle_pan_gravity снимает флаг enabled у источника Пана");

    // Разность ускорений в той же точке и в то же время - в точности
    // тяготение Пана; если флаг enabled игнорируется, разность нулевая
    const sim::Vec2 gravity_without_pan = simulation.gravity_acceleration_at(sample);
    const sim::Vec2 expected_pan_pull = (pan_position - sample).normalized()
        * (sim::constants::gravitational_constant * scenarios::lr5_parameters::pan_mass
            / (50'000.0 * 50'000.0));

    check(near(gravity_with_pan.x - gravity_without_pan.x, expected_pan_pull.x, 1e-9)
              && near(gravity_with_pan.y - gravity_without_pan.y, expected_pan_pull.y, 1e-9),
          "после toggle_pan_gravity Пан не вносит вклад в ускорение");

    // Пан намного легче Сатурна и нигде не выигрывает сравнение ускорений,
    // поэтому доминирующим телом обязан оставаться Сатурн: круговая скорость
    // после отключения Пана остаётся "сатурнианской", а не пановской
    const sim::Vec2 relative_to_saturn = sample - saturn_position;
    const sim::Vec2 saturn_circular = saturn_velocity
        + sim::perpendicular(relative_to_saturn).normalized()
            * std::sqrt(
                sim::constants::gravitational_constant * scenarios::lr5_parameters::saturn_mass
                    / relative_to_saturn.length()
            );
    const sim::Vec2 circular_after_toggle = simulation.circular_orbit_velocity_at(sample);

    check(near(circular_after_toggle.x, saturn_circular.x, 1e-9)
              && near(circular_after_toggle.y, saturn_circular.y, 1e-9),
          "отключённый Пан не становится доминирующим телом круговой орбиты");

    simulation.toggle_gravity_source(scenarios::lr5_pan);
    check(simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_pan).value().enabled,
          "повторный toggle_pan_gravity возвращает флаг enabled Пана");

    const sim::Vec2 gravity_restored = simulation.gravity_acceleration_at(sample);
    check(near(gravity_restored.x, gravity_with_pan.x, 1e-12)
              && near(gravity_restored.y, gravity_with_pan.y, 1e-12),
          "вклад Пана в ускорение полностью восстанавливается");
}

// Проверяет коррекцию орбиты станции
void test_stationkeeping_and_undocked_ship() {
    auto enabled = scenarios::make_lr5_simulation(42);
    auto disabled = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(enabled);
    undock_active_spacecraft(disabled);
    disabled.toggle_stationkeeping(scenarios::require_lr5_solar_station(disabled).id);

    for (int step = 0; step < 120; step++) {
        enabled.step(sim::constants::fixed_time_step, {});
        disabled.step(sim::constants::fixed_time_step, {});
    }

    check(
        (enabled.active_spacecraft().body.position
            - disabled.active_spacecraft().body.position).length() < 1e-7,
        "stationkeeping не действует на отстыкованный корабль"
    );

    auto correction = scenarios::make_lr5_simulation(42);
    sim::WorldGeometryFixture::station_for_setup(correction, scenarios::lr5_solar_station).body.position.x += 1'000.0;
    const double fuel_before = scenarios::require_lr5_solar_station(correction).stationkeeping_fuel_mass;
    correction.step(sim::constants::fixed_time_step, {});

    check(scenarios::require_lr5_solar_station(correction).telemetry.stationkeeping_state
              == sim::StationkeepingState::Correcting,
          "коррекция включается за пределами мёртвой зоны");
    check(scenarios::require_lr5_solar_station(correction).stationkeeping_fuel_mass < fuel_before,
          "реальная тяга stationkeeping расходует топливо");

    auto attitude = scenarios::make_lr5_simulation(42);
    sim::WorldGeometryFixture::station_for_setup(attitude, scenarios::lr5_solar_station).body.angle = 0.20;
    const double attitude_fuel_before = scenarios::require_lr5_solar_station(attitude)
        .stationkeeping_fuel_mass;
    attitude.step(sim::constants::fixed_time_step, {});

    check(scenarios::require_lr5_solar_station(attitude).telemetry.attitude_control_torque < 0.0
              && scenarios::require_lr5_solar_station(attitude).body.angular_velocity < 0.0,
          "система ориентации создаёт ограниченный момент против поворота");
    check(scenarios::require_lr5_solar_station(attitude).telemetry.attitude_control_mass_flow > 0.0
              && scenarios::require_lr5_solar_station(attitude).stationkeeping_fuel_mass < attitude_fuel_before,
          "стабилизация ориентации расходует реальное станционное топливо");
}

// Проверяет физику стыковки
void test_docking_and_undocking_conservation() {
    auto undocking = scenarios::make_lr5_simulation(42);
    undocking.toggle_stationkeeping(scenarios::require_lr5_solar_station(undocking).id);
    const double total_mass_before = scenarios::require_lr5_solar_station(undocking).body.mass;
    const sim::Vec2 momentum_before = scenarios::require_lr5_solar_station(undocking).body.velocity
        * total_mass_before;
    sim::SpacecraftWrite& ship = sim::WorldGeometryFixture::active_ship_for_setup(undocking);
    const sim::DockingResult result = undocking.try_toggle_docking();
    const double total_mass_after = scenarios::require_lr5_solar_station(undocking).body.mass + ship.total_mass();
    const sim::Vec2 momentum_after = scenarios::require_lr5_solar_station(undocking).body.velocity
        * scenarios::require_lr5_solar_station(undocking).body.mass + ship.body.velocity * ship.total_mass();

    check(result.success && near(total_mass_before, total_mass_after, 1e-12),
          "отстыковка сохраняет массу");
    check((momentum_after - momentum_before).length()
              / std::max(1.0, momentum_before.length()) < 1e-12,
          "разделительный импульс сохраняет линейный импульс");

    const sim::DockingPort& port = scenarios::require_lr5_solar_station(undocking).ports[2];
    const sim::Vec2 port_position = scenarios::require_lr5_solar_station(undocking).world_point(
        port.local_position
    );
    const sim::Vec2 port_normal = scenarios::require_lr5_solar_station(undocking).world_direction(
        port.outward_normal
    );

    ship.body.angle = std::atan2(port_normal.y, port_normal.x);
    ship.body.position = port_position + port_normal * (ship.length * 0.5);
    ship.previous_position = ship.body.position;
    ship.body.velocity = scenarios::require_lr5_solar_station(undocking).body.velocity
        + sim::perpendicular(ship.body.position - scenarios::require_lr5_solar_station(undocking).body.position)
            * scenarios::require_lr5_solar_station(undocking).body.angular_velocity;
    ship.body.angular_velocity = scenarios::require_lr5_solar_station(undocking).body.angular_velocity
        + 3.0 * sim::constants::pi / 180.0;

    check(!undocking.docking_solution().can_dock,
          "финальная защёлка блокируется при лишней угловой скорости");

    ship.body.angular_velocity = scenarios::require_lr5_solar_station(undocking).body.angular_velocity;

    const double mass_before_docking = scenarios::require_lr5_solar_station(undocking).body.mass
        + ship.total_mass();
    const sim::Vec2 momentum_before_docking = scenarios::require_lr5_solar_station(undocking).body.velocity
        * scenarios::require_lr5_solar_station(undocking).body.mass + ship.body.velocity * ship.total_mass();
    const double angular_momentum_before_docking = scenarios::require_lr5_solar_station(undocking).body.inertia
        * scenarios::require_lr5_solar_station(undocking).body.angular_velocity
        + cross(
            scenarios::require_lr5_solar_station(undocking).body.position,
            scenarios::require_lr5_solar_station(undocking).body.velocity * scenarios::require_lr5_solar_station(undocking).body.mass
        )
        + ship.body.inertia * ship.body.angular_velocity
        + cross(ship.body.position, ship.body.velocity * ship.total_mass());
    const sim::DockingResult docking_result = undocking.try_toggle_docking();
    const sim::Vec2 momentum_after_docking = scenarios::require_lr5_solar_station(undocking).body.velocity
        * scenarios::require_lr5_solar_station(undocking).body.mass;
    const double angular_momentum_after_docking = scenarios::require_lr5_solar_station(undocking).body.inertia
        * scenarios::require_lr5_solar_station(undocking).body.angular_velocity
        + cross(
            scenarios::require_lr5_solar_station(undocking).body.position,
            scenarios::require_lr5_solar_station(undocking).body.velocity * scenarios::require_lr5_solar_station(undocking).body.mass
        );

    check(docking_result.success && docking_result.docked
              && near(scenarios::require_lr5_solar_station(undocking).body.mass, mass_before_docking, 1e-12),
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

// Регрессионный тест: полный цикл стыковка-расстыковка сохраняет
// суммарные линейный импульс и момент импульса системы «станция + корабль»
void test_dock_undock_roundtrip_conservation() {
    auto simulation = scenarios::make_lr5_simulation(42);
    // Отключаем коррекцию, чтобы фоновая тяга не мешала измерению
    simulation.toggle_stationkeeping(scenarios::require_lr5_solar_station(simulation).id);
    sim::SpacecraftWrite& ship = sim::WorldGeometryFixture::active_ship_for_setup(simulation);
    undock_active_spacecraft(simulation);

    // Ставим корабль в точную стыковочную позу порта ID 2
    const sim::DockingPort& port = scenarios::require_lr5_solar_station(simulation).ports[2];
    const sim::Vec2 port_position = scenarios::require_lr5_solar_station(simulation).world_point(
        port.local_position
    );
    const sim::Vec2 port_normal = scenarios::require_lr5_solar_station(simulation).world_direction(
        port.outward_normal
    );
    ship.body.angle = std::atan2(port_normal.y, port_normal.x);
    ship.body.position = port_position + port_normal * (ship.length * 0.5);
    ship.previous_position = ship.body.position;
    ship.body.velocity = scenarios::require_lr5_solar_station(simulation).body.velocity
        + sim::perpendicular(
            ship.body.position - scenarios::require_lr5_solar_station(simulation).body.position
        ) * scenarios::require_lr5_solar_station(simulation).body.angular_velocity;
    ship.body.angular_velocity = scenarios::require_lr5_solar_station(simulation).body.angular_velocity;

    // Суммарные p и L системы «станция + корабль» относительно мирового начала
    const auto system_momentum = [&]() {
        return scenarios::require_lr5_solar_station(simulation).body.velocity
                * scenarios::require_lr5_solar_station(simulation).body.mass
            + ship.body.velocity * ship.total_mass();
    };
    const auto system_angular_momentum = [&]() {
        return scenarios::require_lr5_solar_station(simulation).body.inertia
                * scenarios::require_lr5_solar_station(simulation).body.angular_velocity
            + cross(
                scenarios::require_lr5_solar_station(simulation).body.position,
                scenarios::require_lr5_solar_station(simulation).body.velocity
                    * scenarios::require_lr5_solar_station(simulation).body.mass
            )
            + ship.body.inertia * ship.body.angular_velocity
            + cross(ship.body.position, ship.body.velocity * ship.total_mass());
    };

    const double mass_before = scenarios::require_lr5_solar_station(simulation).body.mass
        + ship.total_mass();
    const sim::Vec2 momentum_before = system_momentum();
    const double angular_before = system_angular_momentum();

    const sim::DockingResult docking = simulation.try_toggle_docking();
    check(docking.success && docking.docked,
          "корабль стыкуется к порту из точной позы");
    const sim::DockingResult undocking = simulation.try_toggle_docking();
    check(undocking.success && !undocking.docked,
          "корабль расстыковывается сразу после стыковки");

    const double mass_after = scenarios::require_lr5_solar_station(simulation).body.mass
        + ship.total_mass();
    const sim::Vec2 momentum_after = system_momentum();
    const double angular_after = system_angular_momentum();

    check(near(mass_before, mass_after, 1e-12),
          "цикл стыковка-расстыковка сохраняет суммарную массу");
    check(near(momentum_after.x, momentum_before.x, 1e-9)
              && near(momentum_after.y, momentum_before.y, 1e-9),
          "цикл стыковка-расстыковка сохраняет суммарный линейный импульс");
    // После исправления разделительный импульс приложен в точке порта:
    // корабль получает собственный угловой импульс, поэтому ω корабля
    // и станции после расстыковки различаются и проверять можно только
    // суммарный момент импульса системы
    check(near(angular_after, angular_before, 1e-9),
          "цикл стыковка-расстыковка сохраняет суммарный момент импульса");
}

// Проверяет центр масс с линкором
void test_station_center_of_mass() {
    auto simulation = scenarios::make_lr5_simulation(42);
    const double offset_with_battleship = scenarios::require_lr5_solar_station(simulation)
        .center_of_mass_offset.length();
    select_spacecraft(simulation, sim::SpacecraftClass::HeavyBattleship);
    const sim::DockingResult result = simulation.try_toggle_docking();
    const double offset_without_battleship = scenarios::require_lr5_solar_station(simulation)
        .center_of_mass_offset.length();

    check(result.success && offset_with_battleship > 50.0,
          "линкор заметно смещает общий центр масс комплекса");
    check(offset_without_battleship < offset_with_battleship,
          "после отстыковки центр масс возвращается к станции");
}

// Проверяет безопасную отстыковку
void test_undocking_geometry_and_station_rotation() {
    auto simulation = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& cruiser = select_spacecraft(
        simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    const sim::Vec2 cruiser_position_before = cruiser.body.position;
    const sim::RigidBody2D composite_before = scenarios::require_lr5_solar_station(simulation).body;
    const sim::Vec2 cruiser_velocity_before = cruiser.body.velocity;
    const sim::Vec2 structural_origin_before = scenarios::require_lr5_solar_station(simulation).structural_origin();
    const double station_angle_before = scenarios::require_lr5_solar_station(simulation).body.angle;
    const sim::DockingPort& port = scenarios::require_lr5_solar_station(simulation).ports[7];
    const sim::Vec2 outward_normal = scenarios::require_lr5_solar_station(simulation).world_direction(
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
    const sim::RigidBody2D station_after = scenarios::require_lr5_solar_station(simulation).body;
    const auto first_moment = (station_after.position - composite_before.position) * station_after.mass
        + (cruiser.body.position - composite_before.position) * cruiser.body.mass;
    const auto angular = [&](const auto& body) {
        return body.inertia * body.angular_velocity + sim::cross(body.position - composite_before.position,
            (body.velocity - composite_before.velocity) * body.mass);
    };

    check(result.success && separation.length() < 1e-9
              && dot(cruiser.body.velocity - cruiser_velocity_before, outward_normal) > 0.9,
          "крейсер получает отделяющий импульс наружу без скачка положения");
    const auto position_roundoff = 8.0 * std::numeric_limits<double>::epsilon() * composite_before.position.length();
    const auto local_momentum = (station_after.velocity - composite_before.velocity).length() * station_after.mass
        + (cruiser.body.velocity - composite_before.velocity).length() * cruiser.body.mass;
    const auto angular_roundoff = position_roundoff * local_momentum
        + std::abs(angular(composite_before)) * 1e-11 + 1e-3;
    check(first_moment.length() / composite_before.mass <= position_roundoff &&
              std::abs(angular(station_after) + angular(cruiser.body) - angular(composite_before)) < angular_roundoff,
          "разделение сохраняет положение общего центра масс и момент импульса");
    check((scenarios::require_lr5_solar_station(simulation).structural_origin() - structural_origin_before).length()
              < 1e-7,
          "конструктивный центр станции не телепортируется при отстыковке");
    check((simulation.find_spacecraft(interceptor_id)->body.position
              - interceptor_position_before).length() < 1e-7
              && (simulation.find_spacecraft(battleship_id)->body.position
              - battleship_position_before).length() < 1e-7,
          "оставшиеся пристыкованные корабли не меняют положение скачком");
    check(std::abs(sim::normalize_angle(
              scenarios::require_lr5_solar_station(simulation).body.angle - station_angle_before
          )) < 1e-12
              && std::abs(scenarios::require_lr5_solar_station(simulation).body.angular_velocity) < 1e-3,
          "отстыковка не создаёт искусственную сильную раскрутку станции");

    auto battleship_undocking = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& battleship = select_spacecraft(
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
    auto simulation = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& ship = select_spacecraft(simulation, spacecraft_class);
    undock_active_spacecraft(simulation);
    sim::WorldGeometryFixture::clear_asteroids(simulation);

    const sim::DockingPort& port = scenarios::require_lr5_solar_station(simulation).ports[port_id];
    const sim::Vec2 port_position = scenarios::require_lr5_solar_station(simulation).world_point(
        port.local_position
    );
    const sim::Vec2 normal = scenarios::require_lr5_solar_station(simulation).world_direction(
        port.outward_normal
    );
    const double target_angle = std::atan2(normal.y, normal.x);
    const sim::Vec2 desired_stern = port_position + normal * 150.0;

    ship.body.angle = target_angle + 30.0 * sim::constants::pi / 180.0;
    ship.body.angular_velocity = scenarios::require_lr5_solar_station(simulation).body.angular_velocity;
    ship.body.position = desired_stern + sim::rotated(
        {ship.length * 0.5, 0.0},
        ship.body.angle
    );
    ship.previous_position = ship.body.position;

    const sim::Vec2 desired_stern_velocity = scenarios::require_lr5_solar_station(simulation).body.velocity
        + sim::perpendicular(desired_stern - scenarios::require_lr5_solar_station(simulation).body.position)
            * scenarios::require_lr5_solar_station(simulation).body.angular_velocity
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
    const auto fuel_at_capture = ship.fuel_mass;
    const auto health_at_capture = ship.hit_points;
    const auto station_mass_at_capture = scenarios::require_lr5_solar_station(simulation).body.mass;

    for (int step = 0; step < maximum_steps && !ship.docked(); step++) {
        simulation.step(sim::constants::fixed_time_step, {});
    }

    const bool success = ship.docking
        && ship.docking->station_id == scenarios::require_lr5_solar_station(simulation).id
        && ship.docking->port_id == port_id
        && scenarios::require_lr5_solar_station(simulation).ports[port_id].occupied_ship == ship.id
        && ship.hit_points == health_at_capture && ship.fuel_mass > 0 && ship.fuel_mass < fuel_at_capture
        && scenarios::require_lr5_solar_station(simulation).body.mass > station_mass_at_capture;

    if (!success) {
        const sim::DockingSolution solution = simulation.docking_solution();
        const sim::Vec2 final_port_position = scenarios::require_lr5_solar_station(simulation).world_point(
            scenarios::require_lr5_solar_station(simulation).ports[port_id].local_position
        );
        const sim::Vec2 final_normal = scenarios::require_lr5_solar_station(simulation).world_direction(
            scenarios::require_lr5_solar_station(simulation).ports[port_id].outward_normal
        );
        const sim::Vec2 center_error = final_port_position
            + final_normal * (ship.length * 0.5) - ship.body.position;
        std::cerr << "Soft capture diagnostics: class="
                  << static_cast<int>(spacecraft_class)
                  << " port=" << port_id
                  << " assist=" << ship.docking_assist.has_value()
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
              100.0
          ), "мягкий захват доводит линкор до порта H-1");

    auto simulation = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& cruiser = select_spacecraft(
        simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(simulation);
    sim::WorldGeometryFixture::clear_asteroids(simulation);

    const sim::DockingPort& cruiser_port = scenarios::require_lr5_solar_station(simulation).ports[7];
    const sim::Vec2 cruiser_port_position = scenarios::require_lr5_solar_station(simulation).world_point(
        cruiser_port.local_position
    );
    const sim::Vec2 cruiser_normal = scenarios::require_lr5_solar_station(simulation).world_direction(
        cruiser_port.outward_normal
    );
    cruiser.body.angle = std::atan2(cruiser_normal.y, cruiser_normal.x);
    cruiser.body.position = cruiser_port_position
        + cruiser_normal * (cruiser.length * 0.5 + 100.0);
    cruiser.previous_position = cruiser.body.position;
    cruiser.body.velocity = scenarios::require_lr5_solar_station(simulation).body.velocity;
    cruiser.body.angular_velocity = scenarios::require_lr5_solar_station(simulation).body.angular_velocity;

    const sim::DockingResult cruiser_capture = simulation.try_toggle_docking();
    simulation.cycle_active_spacecraft();
    sim::SpacecraftWrite& battleship = sim::WorldGeometryFixture::active_ship_for_setup(simulation);
    const sim::DockingResult battleship_undock = simulation.try_toggle_docking();

    simulation.step(sim::constants::fixed_time_step, {});

    const bool cruiser_uses_own_port = (
        cruiser.docking_assist && cruiser.docking_assist->port_id == 7
    ) || (cruiser.docking && cruiser.docking->port_id == 7);
    const bool port_nine_is_not_cruiser = scenarios::require_lr5_solar_station(simulation).ports[9]
        .occupied_ship != cruiser.id;

    check(cruiser_capture.assisting && battleship_undock.success
              && !battleship.docked() && cruiser_uses_own_port
              && port_nine_is_not_cruiser,
          "F + Tab не подменяет стыковочное решение одного корабля другим");
}

// Создает астероид для теста упреждения
sim::Asteroid make_railgun_target(
    const sim::SpacecraftRead& ship,
    std::uint32_t id,
    const sim::Vec2& relative_position,
    const sim::Vec2& relative_velocity
) {
    sim::Asteroid asteroid;
    asteroid.id = id;
    asteroid.current_system_id = ship.current_system_id;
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
    auto simulation = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& cruiser = select_spacecraft(
        simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(simulation);
    sim::WorldGeometryFixture::clear_asteroids(simulation);
    cruiser.body.position += {20'000.0, 0.0};
    cruiser.previous_position = cruiser.body.position;
    cruiser.body.angle = 0.0;

    sim::WorldGeometryFixture::insert_asteroid(simulation, make_railgun_target(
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

    auto immediate_fire = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& second_cruiser = select_spacecraft(
        immediate_fire,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(immediate_fire);
    sim::WorldGeometryFixture::clear_asteroids(immediate_fire);
    second_cruiser.body.position += {20'000.0, 0.0};
    second_cruiser.previous_position = second_cruiser.body.position;
    second_cruiser.body.angle = 0.0;
    sim::WorldGeometryFixture::insert_asteroid(immediate_fire, make_railgun_target(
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
        auto simulation = scenarios::make_lr5_simulation(42);
        sim::SpacecraftWrite& ship = select_spacecraft(simulation, spacecraft_class);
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
    auto simulation = scenarios::make_lr5_simulation(42);
    bool valid_mass = true;

    for (const sim::AsteroidRead& asteroid : simulation.asteroids()) {
        const sim::WorldSystem* system = simulation.find_star_system(
            asteroid.current_system_id
        );
        const double expected_mass = 4.0 / 3.0 * sim::constants::pi
            * std::pow(asteroid.radius, 3.0) * asteroid.density;
        const double expected_inertia = 0.4 * expected_mass
            * asteroid.radius * asteroid.radius;

        valid_mass = valid_mass && system
            && asteroid.radius >= system->asteroid_field.minimum_radius
            && asteroid.radius <= system->asteroid_field.maximum_radius
            && asteroid.density >= system->asteroid_field.minimum_density
            && asteroid.density <= system->asteroid_field.maximum_density
            && near(asteroid.body.mass, expected_mass, 1e-12)
            && near(asteroid.body.inertia, expected_inertia, 1e-12);
    }

    check(valid_mass, "масса и момент инерции астероидов вычисляются по объёму");

    auto baseline = scenarios::make_lr5_simulation(42);
    sim::WorldGeometryFixture::clear_asteroids(simulation);
    sim::WorldGeometryFixture::clear_asteroids(baseline);
    sim::WorldGeometryFixture::station_for_setup(simulation, scenarios::lr5_solar_station).stationkeeping_enabled = false;
    sim::WorldGeometryFixture::station_for_setup(baseline, scenarios::lr5_solar_station).stationkeeping_enabled = false;
    sim::WorldGeometryFixture::station_for_setup(baseline, scenarios::lr5_solar_station).shield_radius = 0.0;
    sim::WorldGeometryFixture::station_for_setup(simulation, scenarios::lr5_solar_station).colliders.clear();
    sim::WorldGeometryFixture::station_for_setup(baseline, scenarios::lr5_solar_station).colliders.clear();

    sim::Asteroid asteroid;
    asteroid.id = 90'001;
    asteroid.current_system_id = scenarios::require_lr5_solar_station(simulation).current_system_id;
    asteroid.motion = sim::AsteroidMotion::Gravitating;
    asteroid.radius = 20.0;
    asteroid.density = 2'000.0;
    asteroid.body.mass = 4.0 / 3.0 * sim::constants::pi
        * std::pow(asteroid.radius, 3.0) * asteroid.density;
    asteroid.body.inertia = 0.4 * asteroid.body.mass
        * asteroid.radius * asteroid.radius;
    asteroid.body.position = scenarios::require_lr5_solar_station(simulation).structural_origin()
        + sim::Vec2{0.0, 1'000.0};
    asteroid.previous_position = asteroid.body.position;
    asteroid.body.velocity = scenarios::require_lr5_solar_station(simulation).body.velocity;
    sim::WorldGeometryFixture::insert_asteroid(simulation, asteroid);
    sim::WorldGeometryFixture::insert_asteroid(baseline, asteroid);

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

    check(simulation.asteroids().front().motion == sim::AsteroidMotion::Gravitating,
          "щит освобождает статический астероид и передаёт его физике");

    const sim::Vec2 station_impulse = (
        scenarios::require_lr5_solar_station(simulation).body.velocity - scenarios::require_lr5_solar_station(baseline).body.velocity
    ) * scenarios::require_lr5_solar_station(simulation).body.mass;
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
    const sim::SpacecraftRead& ship,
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
    asteroid.current_system_id = ship.current_system_id;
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
    auto light_simulation = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(light_simulation);
    sim::WorldGeometryFixture::clear_asteroids(light_simulation);
    sim::SpacecraftWrite& interceptor = sim::WorldGeometryFixture::active_ship_for_setup(light_simulation);
    interceptor.body.position += {5'000.0, 0.0};
    interceptor.previous_position = interceptor.body.position;
    sim::WorldGeometryFixture::insert_asteroid(light_simulation,
        make_impact_asteroid(interceptor, 10.0, 3'000.0, 400.0)
    );
    const sim::Vec2 interceptor_velocity_before = interceptor.body.velocity;
    light_simulation.step(sim::constants::fixed_time_step, {});
    const double interceptor_delta_velocity = (
        interceptor.body.velocity - interceptor_velocity_before
    ).length();

    auto heavy_simulation = scenarios::make_lr5_simulation(42);
    select_spacecraft(heavy_simulation, sim::SpacecraftClass::HeavyBattleship);
    undock_active_spacecraft(heavy_simulation);
    sim::WorldGeometryFixture::clear_asteroids(heavy_simulation);
    sim::SpacecraftWrite& battleship = sim::WorldGeometryFixture::active_ship_for_setup(heavy_simulation);
    battleship.body.position += {5'000.0, 0.0};
    battleship.previous_position = battleship.body.position;
    sim::WorldGeometryFixture::insert_asteroid(heavy_simulation,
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

// Проверяет импульс при пролёте через корпус за один физический шаг
void test_spacecraft_asteroid_continuous_collision() {
    auto simulation = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(simulation);
    sim::WorldGeometryFixture::clear_asteroids(simulation);

    sim::SpacecraftWrite& ship = sim::WorldGeometryFixture::active_ship_for_setup(simulation);
    ship.body.angle = 0.0;
    ship.body.angular_velocity = 0.0;
    ship.body.position += {5'000.0, 0.0};
    ship.previous_position = ship.body.position;

    const sim::CircleCollider& collider = ship.colliders.back();
    const sim::Vec2 collider_center = ship.body.position + collider.local_center;

    sim::Asteroid asteroid;
    asteroid.id = 80'010;
    asteroid.current_system_id = ship.current_system_id;
    asteroid.motion = sim::AsteroidMotion::Inertial;
    asteroid.radius = 8.0;
    asteroid.density = 2'000.0;
    asteroid.body.mass = 4.0 / 3.0 * sim::constants::pi
        * std::pow(asteroid.radius, 3.0) * asteroid.density;
    asteroid.body.inertia = 0.4 * asteroid.body.mass
        * asteroid.radius * asteroid.radius;
    asteroid.body.position = collider_center + sim::Vec2{55.0, 0.0};
    asteroid.previous_position = asteroid.body.position;
    asteroid.body.velocity = ship.body.velocity + sim::Vec2{-12'000.0, 0.0};
    const sim::Vec2 asteroid_velocity_before = asteroid.body.velocity;
    sim::WorldGeometryFixture::insert_asteroid(simulation, asteroid);

    simulation.step(sim::constants::fixed_time_step, {});

    const sim::AsteroidRead& result = simulation.asteroids().front();
    check(ship.hit_points < ship.maximum_hit_points,
          "CCD обнаруживает астероид, пролетающий через корпус между шагами");
    check((result.body.velocity - asteroid_velocity_before).length() > 1.0,
          "импульс CCD прикладывается в фактической точке первого контакта");
}

// Проверяет внецентренный удар и детерминизм step
void test_battleship_impact_and_step_determinism() {
    auto initial = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& ship = select_spacecraft(
        initial,
        sim::SpacecraftClass::HeavyBattleship
    );
    undock_active_spacecraft(initial);
    sim::WorldGeometryFixture::clear_asteroids(initial);

    ship.body.angle = 0.0;
    ship.body.angular_velocity = 0.0;
    ship.body.position += {5'000.0, 0.0};
    ship.previous_position = ship.body.position;
    ship.body.velocity = initial.circular_orbit_velocity_at(ship.body.position);

    const sim::CircleCollider& collider = ship.colliders.back();
    const sim::Vec2 collider_center = ship.body.position + collider.local_center;

    sim::Asteroid asteroid;
    asteroid.id = 80'002;
    asteroid.current_system_id = ship.current_system_id;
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
    sim::WorldGeometryFixture::insert_asteroid(initial, asteroid);

    sim::Simulation collision = initial;
    sim::Simulation baseline = initial;
    sim::WorldGeometryFixture::suppress_asteroid_contact(baseline, asteroid.current_system_id, asteroid.id);

    collision.step(sim::constants::fixed_time_step, {});
    baseline.step(sim::constants::fixed_time_step, {});

    const sim::SpacecraftRead& collided_ship = collision.active_spacecraft();
    const sim::SpacecraftRead& baseline_ship = baseline.active_spacecraft();
    const sim::AsteroidRead& collided_asteroid = collision.asteroids().front();
    const sim::AsteroidRead& baseline_asteroid = baseline.asteroids().front();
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

    // Time warp реализован в Application::run и просто повторяет вызовы step,
    // поэтому здесь проверяем честный детерминизм: две копии одного состояния
    // после идентичных 240 шагов остаются битово одинаковыми
    sim::Simulation replay_one = initial;
    sim::Simulation replay_two = initial;

    for (int step = 0; step < 240; step++) {
        replay_one.step(sim::constants::fixed_time_step, {});
        replay_two.step(sim::constants::fixed_time_step, {});
    }

    const sim::RigidBody2D& first_body = replay_one.active_spacecraft().body;
    const sim::RigidBody2D& second_body = replay_two.active_spacecraft().body;

    check((first_body.position - second_body.position).length() < 1e-9
              && (first_body.velocity - second_body.velocity).length() < 1e-9
              && std::abs(sim::normalize_angle(first_body.angle - second_body.angle)) < 1e-12
              && std::abs(first_body.angular_velocity - second_body.angular_velocity) < 1e-12,
          "столкновение детерминировано при одинаковых физических шагах");
}

// Проверяет столкновение со статическим астероидом
void test_static_asteroid_release_and_stable_contact() {
    auto collision_simulation = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& ship = select_spacecraft(
        collision_simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(collision_simulation);
    sim::WorldGeometryFixture::clear_asteroids(collision_simulation);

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
    asteroid.current_system_id = ship.current_system_id;
    asteroid.motion = sim::AsteroidMotion::Static;
    asteroid.orbit_parent_body_id = scenarios::lr5_saturn;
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
        - collision_simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_saturn).value().position;
    asteroid.anchor_time = collision_simulation.time();
    sim::WorldGeometryFixture::insert_asteroid(collision_simulation, asteroid);

    sim::Simulation baseline_simulation = collision_simulation;
    sim::WorldGeometryFixture::suppress_asteroid_contact(baseline_simulation, asteroid.current_system_id, asteroid.id);

    collision_simulation.step(sim::constants::fixed_time_step, {});
    baseline_simulation.step(sim::constants::fixed_time_step, {});

    const sim::SpacecraftRead& collided_ship = collision_simulation.active_spacecraft();
    const sim::SpacecraftRead& baseline_ship = baseline_simulation.active_spacecraft();
    const sim::AsteroidRead& released = collision_simulation.asteroids().front();
    const sim::AsteroidRead& baseline_asteroid = baseline_simulation.asteroids().front();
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
    auto simulation = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& ship = select_spacecraft(
        simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    sim::WorldGeometryFixture::clear_asteroids(simulation);

    if (port_id != 7) {
        undock_active_spacecraft(simulation);

        const sim::DockingPort& target_port = scenarios::require_lr5_solar_station(simulation).ports[port_id];
        const sim::Vec2 port_position = scenarios::require_lr5_solar_station(simulation).world_point(
            target_port.local_position
        );
        const sim::Vec2 normal = scenarios::require_lr5_solar_station(simulation).world_direction(
            target_port.outward_normal
        );

        ship.body.angle = std::atan2(normal.y, normal.x);
        ship.body.angular_velocity = scenarios::require_lr5_solar_station(simulation).body.angular_velocity;
        ship.body.position = port_position + normal * (ship.length * 0.5);
        ship.previous_position = ship.body.position;
        ship.body.velocity = scenarios::require_lr5_solar_station(simulation).body.velocity
            + sim::perpendicular(
                ship.body.position - scenarios::require_lr5_solar_station(simulation).body.position
            ) * scenarios::require_lr5_solar_station(simulation).body.angular_velocity;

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

    const sim::DockingPort& port = scenarios::require_lr5_solar_station(simulation).ports[port_id];
    const sim::Vec2 port_position = scenarios::require_lr5_solar_station(simulation).world_point(
        port.local_position
    );
    const sim::Vec2 normal = scenarios::require_lr5_solar_station(simulation).world_direction(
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

    auto outside_simulation = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& outside_ship = select_spacecraft(
        outside_simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(outside_simulation);
    sim::WorldGeometryFixture::clear_asteroids(outside_simulation);
    outside_ship.body.angle = 0.0;
    outside_ship.body.position = scenarios::require_lr5_solar_station(outside_simulation).structural_origin();
    outside_ship.previous_position = outside_ship.body.position;
    outside_ship.body.velocity = scenarios::require_lr5_solar_station(outside_simulation).body.velocity;
    const sim::Vec2 relative_before = outside_ship.body.position
        - scenarios::require_lr5_solar_station(outside_simulation).structural_origin();

    outside_simulation.step(sim::constants::fixed_time_step, {});

    const sim::Vec2 relative_after = outside_ship.body.position
        - scenarios::require_lr5_solar_station(outside_simulation).structural_origin();

    check((relative_after - relative_before).length() > 1.0,
          "вне докового коридора коллайдеры станции продолжают выталкивать корабль");

    auto occupied_simulation = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& interceptor = sim::WorldGeometryFixture::active_ship_for_setup(occupied_simulation);
    undock_active_spacecraft(occupied_simulation);
    sim::WorldGeometryFixture::clear_asteroids(occupied_simulation);
    const sim::DockingPort& occupied_port = scenarios::require_lr5_solar_station(occupied_simulation).ports[7];
    const sim::Vec2 occupied_position = scenarios::require_lr5_solar_station(occupied_simulation).world_point(
        occupied_port.local_position
    );
    const sim::Vec2 occupied_normal = scenarios::require_lr5_solar_station(occupied_simulation).world_direction(
        occupied_port.outward_normal
    );
    interceptor.body.angle = std::atan2(occupied_normal.y, occupied_normal.x);
    interceptor.body.position = occupied_position + occupied_normal * 10.0;
    interceptor.previous_position = interceptor.body.position;
    interceptor.body.velocity = scenarios::require_lr5_solar_station(occupied_simulation).body.velocity;
    const double distance_before = (
        interceptor.body.position - occupied_position
    ).length();

    occupied_simulation.step(sim::constants::fixed_time_step, {});

    const double distance_after = (
        interceptor.body.position
            - scenarios::require_lr5_solar_station(occupied_simulation).world_point(occupied_port.local_position)
    ).length();

    check(distance_after > distance_before + 1.0,
          "занятый другим кораблём порт не отключает станционную коллизию");
}

// Проверяет характеристики линкора
void test_battleship_parameters_and_weapons() {
    auto simulation = scenarios::make_lr5_simulation(42);
    sim::SpacecraftWrite& ship = select_spacecraft(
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

// Регрессионный тест: ракета поражает чужой корабль и не задевает
// корабль-владелец (проверка owner_ship_id в попаданиях ракет)
void test_missile_hits_enemy_but_not_owner() {
    // Сценарий 1: чужой крейсер на траектории получает урон, ракета погибает
    auto hit_simulation = scenarios::make_lr5_simulation(42);
    sim::WorldGeometryFixture::clear_asteroids(hit_simulation);
    sim::SpacecraftWrite& target = select_spacecraft(
        hit_simulation,
        sim::SpacecraftClass::MediumCruiser
    );
    undock_active_spacecraft(hit_simulation);
    sim::SpacecraftWrite& shooter = select_spacecraft(
        hit_simulation,
        sim::SpacecraftClass::Interceptor
    );
    undock_active_spacecraft(hit_simulation);

    // Ставим оба корабля вдали от станции на одну прямую с общей скоростью
    const sim::Vec2 base = scenarios::require_lr5_solar_station(hit_simulation).body.position
        + sim::Vec2{50'000.0, 0.0};
    shooter.body.angle = 0.0;
    shooter.body.angular_velocity = 0.0;
    shooter.body.position = base;
    shooter.previous_position = base;
    shooter.body.velocity = scenarios::require_lr5_solar_station(hit_simulation).body.velocity;
    target.body.angle = 0.0;
    target.body.angular_velocity = 0.0;
    target.body.position = base + sim::Vec2{2'000.0, 0.0};
    target.previous_position = target.body.position;
    target.body.velocity = shooter.body.velocity;

    const double target_hit_points_before = target.hit_points;
    const sim::FireResult fire = hit_simulation.try_fire(
        sim::WeaponType::StandardMissile
    );
    check(fire.success && fire.missile_id.has_value(),
          "перехватчик запускает обычную ракету по чужому кораблю");

    // Ждём попадания или естественного сгорания ракеты
    bool missile_removed = false;
    for (int step = 0; step < 6'000 && !missile_removed; step++) {
        hit_simulation.step(sim::constants::fixed_time_step, {});
        missile_removed = fire.missile_id
            && hit_simulation.find_missile(*fire.missile_id) == nullptr;
    }

    check(missile_removed && target.hit_points < target_hit_points_before,
          "ракета поражает чужой корабль и погибает при попадании");
    check(near(shooter.hit_points, shooter.maximum_hit_points, 1e-12),
          "ракета не наносит урон кораблю-владельцу при вылете из шахты");

    // Сценарий 2: без чужих кораблей на траектории ракета пролетает
    // сквозь позицию владельца без урона и продолжает полёт
    auto owner_simulation = scenarios::make_lr5_simulation(42);
    sim::WorldGeometryFixture::clear_asteroids(owner_simulation);
    sim::SpacecraftWrite& owner = select_spacecraft(
        owner_simulation,
        sim::SpacecraftClass::Interceptor
    );
    undock_active_spacecraft(owner_simulation);

    owner.body.angle = 0.0;
    owner.body.angular_velocity = 0.0;
    owner.body.position = scenarios::require_lr5_solar_station(owner_simulation).body.position
        + sim::Vec2{50'000.0, 0.0};
    owner.previous_position = owner.body.position;
    owner.body.velocity = scenarios::require_lr5_solar_station(owner_simulation).body.velocity;

    const sim::FireResult owner_fire = owner_simulation.try_fire(
        sim::WeaponType::StandardMissile
    );

    for (int step = 0; step < 600; step++) {
        owner_simulation.step(sim::constants::fixed_time_step, {});
    }

    check(owner_fire.success && owner_fire.missile_id.has_value()
              && near(owner.hit_points, owner.maximum_hit_points, 1e-12)
              && owner_simulation.find_missile(*owner_fire.missile_id) != nullptr,
          "ракета пролетает мимо владельца без урона и продолжает полёт");
}

// Проверяет Сатурн и режимы камеры
void test_celestial_collision_and_camera() {
    auto simulation = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(simulation);
    sim::WorldGeometryFixture::clear_asteroids(simulation);
    sim::SpacecraftWrite& ship = sim::WorldGeometryFixture::active_ship_for_setup(simulation);
    const sim::Vec2 saturn_position = simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_saturn).value().position;
    const sim::Vec2 saturn_velocity = simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_saturn).value().velocity;
    ship.body.position = saturn_position
        + sim::Vec2{scenarios::lr5_parameters::saturn_mean_radius + 0.1, 0.0};
    ship.previous_position = ship.body.position;
    ship.body.velocity = saturn_velocity + sim::Vec2{-200.0, 0.0};
    simulation.step(sim::constants::fixed_time_step, {});
    check(!ship.alive(), "столкновение с поверхностью Сатурна уничтожает корабль");

    CameraController camera;
    camera.follow_ship(1, {25.0, -10.0});
    check(camera.mode == CameraMode::FollowShip
              && camera.position.x == 25.0,
          "Home-режим возвращает камеру к кораблю");
    camera.follow_station(7, 1, {1'000.0, -2'000.0});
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
    auto simulation = scenarios::make_lr5_simulation(42);
    bool profiles_match = true;
    std::size_t expected_total = 0;

    for (const sim::WorldGalaxy& galaxy : simulation.universe().galaxies) {
        for (const sim::WorldSystem& system : galaxy.star_systems) {
            const std::size_t count = static_cast<std::size_t>(std::count_if(
                simulation.asteroids().begin(),
                simulation.asteroids().end(),
                [&](const sim::AsteroidRead& asteroid) {
                    return asteroid.current_system_id == system.id;
                }
            ));

            expected_total += system.asteroid_field.target_population;
            profiles_match = profiles_match
                && count == system.asteroid_field.target_population;
        }
    }

    check(profiles_match && simulation.asteroids().size() == expected_total,
          "начальные поля соблюдают профиль каждой звёздной системы");
    check(simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_saturn).value().name == "Сатурн"
              && simulation.gravity_source(scenarios::lr5_solar_system, scenarios::lr5_pan).value().name == "Пан",
          "источники гравитации имеют подписи САТУРН и ПАН");
    check(scenarios::require_lr5_solar_station(simulation).ports[7].occupied_ship.has_value()
              && scenarios::require_lr5_solar_station(simulation).ports[9].occupied_ship.has_value(),
          "средний крейсер и линкор начинают на портах ID 7 и ID 9");
}

// Проверяет станции, корабли и независимые локальные сцены
void test_multi_system_local_scenes() {
    auto simulation = scenarios::make_lr5_simulation(42);
    const sim::WorldSystem* solar = find_system_by_name(simulation, "Solar System");
    const sim::WorldSystem* trappist = find_system_by_name(simulation, "TRAPPIST-1");
    const sim::WorldSystem* andromeda = find_system_by_name(
        simulation,
        "Andromeda Gateway"
    );

    check(solar && trappist && andromeda,
          "три игровые системы доступны локальной симуляции");
    check(simulation.stations().size() == 3,
          "в мире создаются три независимые орбитальные станции");
    check(simulation.spacecrafts().size() == 5,
          "флот игрока содержит пять кораблей из трех систем");

    const auto trappist_station = simulation.find_station(scenarios::lr5_trappist_station);
    const auto andromeda_station = simulation.find_station(scenarios::lr5_andromeda_station);

    check(trappist_station
              && trappist
              && trappist_station->current_system_id == trappist->id
              && trappist_station->ports.size() == 6,
          "исследовательский комплекс имеет систему и шесть собственных портов");
    check(andromeda_station
              && andromeda
              && andromeda_station->current_system_id == andromeda->id
              && andromeda_station->ports.size() == 7
              && andromeda_station->ports[6].dock_class == sim::DockClass::Heavy,
          "бастион Andromeda имеет отдельный тяжелый порт H-1");

    bool docking_references_valid = true;
    bool trappist_ship_found = false;
    bool andromeda_ship_found = false;

    for (const sim::SpacecraftRead& ship : simulation.spacecrafts()) {
        if (ship.id == scenarios::lr5_trappist_ship) {
            trappist_ship_found = trappist
                && ship.current_system_id == trappist->id;
        } else if (ship.id == scenarios::lr5_andromeda_ship) {
            andromeda_ship_found = andromeda
                && ship.current_system_id == andromeda->id;
        }

        if (!ship.docking) {
            continue;
        }

        const sim::OrbitalStationRead* station = simulation.find_station(
            ship.docking->station_id
        );
        docking_references_valid = docking_references_valid
            && station
            && station->current_system_id == ship.current_system_id
            && ship.docking->port_id < station->ports.size()
            && station->ports[ship.docking->port_id].occupied_ship == ship.id;
    }

    check(trappist_ship_found && andromeda_ship_found,
          "дальние системы получают собственные управляемые корабли");
    check(docking_references_valid,
          "каждая начальная стыковка указывает на точную станцию и ее порт");

    bool asteroid_profiles_valid = true;

    for (const sim::WorldGalaxy& galaxy : simulation.universe().galaxies) {
        for (const sim::WorldSystem& system : galaxy.star_systems) {
            for (const sim::AsteroidRead& asteroid : simulation.asteroids()) {
                if (asteroid.current_system_id != system.id) {
                    continue;
                }

                asteroid_profiles_valid = asteroid_profiles_valid
                    && asteroid.radius >= system.asteroid_field.minimum_radius
                    && asteroid.radius <= system.asteroid_field.maximum_radius
                    && asteroid.density >= system.asteroid_field.minimum_density
                    && asteroid.density <= system.asteroid_field.maximum_density;
            }
        }
    }

    check(asteroid_profiles_valid,
          "размер и плотность астероидов соответствуют профилю их системы");

    if (!solar || !trappist_station) {
        return;
    }

    std::vector<std::uint32_t> trappist_asteroid_ids;

    for (const sim::AsteroidRead& asteroid : simulation.asteroids()) {
        if (trappist && asteroid.current_system_id == trappist->id) {
            trappist_asteroid_ids.push_back(asteroid.id);
        }
    }

    sim::WorldGeometryFixture::clear_asteroids(simulation, solar->id);
    simulation.enable_station_asteroid_fields(true);
    simulation.step(sim::constants::fixed_time_step, {});
    simulation.enable_station_asteroid_fields(false);

    const bool trappist_field_preserved = std::all_of(
        trappist_asteroid_ids.begin(),
        trappist_asteroid_ids.end(),
        [&](std::uint32_t asteroid_id) {
            return std::any_of(
                simulation.asteroids().begin(),
                simulation.asteroids().end(),
                [&](const sim::AsteroidRead& asteroid) {
                    return asteroid.id == asteroid_id;
                }
            );
        }
    );
    const std::size_t solar_asteroid_count = static_cast<std::size_t>(std::count_if(
        simulation.asteroids().begin(),
        simulation.asteroids().end(),
        [&](const sim::AsteroidRead& asteroid) {
            return asteroid.current_system_id == solar->id;
        }
    ));

    check(trappist_field_preserved && solar_asteroid_count <= 4,
          "обслуживание одного поля не удаляет астероиды другой системы");

    CameraController camera;
    camera.follow_ship(solar->id, simulation.active_spacecraft().body.position);
    camera.enter_free_mode();
    camera.viewed_system_id = trappist->id;

    check(camera.viewed_system_id == trappist->id
              && simulation.active_spacecraft().current_system_id == solar->id,
          "удаленное наблюдение не меняет управляемый корабль и его систему");
}

// Проверяет гравитацию и поверхность планет общей модели мира
void test_system_gravity_and_celestial_collisions() {
    auto gravity_simulation = scenarios::make_lr5_simulation(42);
    const sim::WorldSystem* solar = find_system_by_name(gravity_simulation, "Solar System");
    const sim::CelestialRead* sun = solar ? find_body_by_name(*solar, "Sun") : nullptr;
    const sim::CelestialRead* earth = solar ? find_body_by_name(*solar, "Earth") : nullptr;

    if (!sun || !earth) {
        check(false, "Солнце и Земля доступны физической модели");
        return;
    }

    const sim::Vec2 outward = (earth->body.position - sun->body.position).normalized();
    const sim::Vec2 sample_position = earth->body.position
        + outward * (earth->radius + 100'000.0);
    const sim::Vec2 gravity = gravity_simulation.gravity_acceleration_at(sample_position);
    const sim::Vec2 toward_earth = (earth->body.position - sample_position).normalized();

    check(sim::dot(gravity, toward_earth) > 5.0,
          "Земля создаёт заметное ускорение рядом со своей поверхностью");

    auto collision_simulation = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(collision_simulation);
    const sim::WorldSystem* collision_solar = find_system_by_name(
        collision_simulation,
        "Solar System"
    );
    const sim::CelestialRead* collision_earth = collision_solar
        ? find_body_by_name(*collision_solar, "Earth")
        : nullptr;

    if (!collision_earth) {
        check(false, "Земля доступна проверке столкновения");
        return;
    }

    sim::SpacecraftWrite& ship = sim::WorldGeometryFixture::active_ship_for_setup(collision_simulation);
    ship.body.position = collision_earth->body.position;
    ship.previous_position = ship.body.position;
    ship.body.velocity = collision_earth->body.velocity;
    collision_simulation.step(sim::constants::fixed_time_step, {});
    const std::vector<sim::SimulationEvent> events = collision_simulation.consume_events();
    const bool event_has_system = std::any_of(
        events.begin(),
        events.end(),
        [&](const sim::SimulationEvent& event) {
            return event.type == sim::SimulationEventType::CelestialImpact
                && event.current_system_id == collision_solar->id;
        }
    );

    check(!ship.alive(), "столкновение с Землёй уничтожает корабль");
    check(event_has_system, "графическое событие хранит систему столкновения");
}

// Проверяет независимое обновление систем и фонового варпа
void test_background_system_updates_and_warp_isolation() {
    auto simulation = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(simulation);

    const sim::BeaconRead* saturn_beacon = find_beacon_by_name(
        simulation,
        "Saturn: beacon 1"
    );
    const sim::BeaconRead* target_beacon = find_beacon_by_name(
        simulation,
        "TRAPPIST-1 e: beacon 1"
    );
    const sim::WorldSystem* solar = find_system_by_name(simulation, "Solar System");
    const sim::WorldSystem* trappist = find_system_by_name(simulation, "TRAPPIST-1");
    const sim::CelestialRead* saturn = solar ? find_body_by_name(*solar, "Saturn") : nullptr;

    if (!saturn_beacon || !target_beacon || !solar || !trappist || !saturn) {
        check(false, "данные межсистемного перехода доступны тесту");
        return;
    }

    sim::SpacecraftWrite& traveling_ship = sim::WorldGeometryFixture::active_ship_for_setup(simulation);
    const std::uint32_t traveling_ship_id = traveling_ship.id;
    traveling_ship.body.position = saturn_beacon->body.position;
    traveling_ship.previous_position = traveling_ship.body.position;
    traveling_ship.body.velocity = saturn_beacon->body.velocity;

    const sim::FireResult fire = simulation.try_fire(sim::WeaponType::StandardMissile);
    const sim::RoutePreviewResult preview = simulation.preview_warp_routes_to_beacon(
        target_beacon->id
    );
    const sim::WarpCommandResult start = preview.success && !preview.routes.empty()
        ? simulation.start_warp_route(preview.routes.front())
        : sim::WarpCommandResult{};

    const sim::Vec2 station_position_before = scenarios::require_lr5_solar_station(simulation).body.position;
    const double station_radius_before = (
        scenarios::require_lr5_solar_station(simulation).body.position - saturn->body.position
    ).length();

    simulation.cycle_active_spacecraft();
    const std::uint32_t observed_ship_id = simulation.active_spacecraft_id_value();

    const auto tick_limit = !preview.routes.empty()
        ? static_cast<int>((preview.routes.front().total_estimated_time
            + 30.0 * preview.routes.front().legs.size()) * travel::ticks_per_second)
        : 0;
    for (int step = 0; step < tick_limit; step++) {
        const sim::SpacecraftRead* background_ship = simulation.find_spacecraft(traveling_ship_id);

        if (background_ship && background_ship->current_system_id == trappist->id) {
            break;
        }

        simulation.step(sim::constants::fixed_time_step, {});
    }

    const sim::SpacecraftRead* arrived_ship = simulation.find_spacecraft(traveling_ship_id);
    const sim::CelestialRead* current_saturn = find_body_by_name(*solar, "Saturn");
    const double station_radius_after = current_saturn
        ? (scenarios::require_lr5_solar_station(simulation).body.position - current_saturn->body.position).length()
        : 0.0;

    check(start.success && arrived_ship && arrived_ship->current_system_id == trappist->id,
          "неактивный корабль завершает межсистемный сегмент варпа");
    check(simulation.active_spacecraft_id_value() == observed_ship_id
              && simulation.active_star_system_id_value() == solar->id,
          "фоновый варп не переключает систему наблюдаемого корабля");
    check((scenarios::require_lr5_solar_station(simulation).body.position - station_position_before).length() > 1.0,
          "станция продолжает двигаться в неактивной Солнечной системе");
    check(near(station_radius_before, station_radius_after, 2.0e-4),
          "станция сохраняет орбитальный радиус в фоновой системе");

    // Ракета обновляется независимо от выбранной системы, поэтому дожидаемся
    // её естественного старения: 12'000 шагов заведомо больше времени жизни
    if (fire.missile_id) {
        for (int step = 0; step < 12'000
             && simulation.find_missile(*fire.missile_id) != nullptr; step++) {
            simulation.step(sim::constants::fixed_time_step, {});
        }
    }

    check(fire.success && fire.missile_id.has_value(),
          "перед варпом запущена обычная ракета для проверки старения");
    check(fire.missile_id
              && simulation.find_missile(*fire.missile_id) == nullptr,
          "ракета в фоновой системе продолжает стареть и удаляется");
}

// Проверяет запреты и отмену противоречивых состояний варпа
void test_warp_state_validation() {
    auto wrong_system_simulation = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(wrong_system_simulation);

    const sim::BeaconRead* saturn_beacon = find_beacon_by_name(
        wrong_system_simulation,
        "Saturn: beacon 1"
    );
    const sim::BeaconRead* earth_beacon = find_beacon_by_name(
        wrong_system_simulation,
        "Earth: beacon 1"
    );
    const sim::WorldSystem* trappist = find_system_by_name(
        wrong_system_simulation,
        "TRAPPIST-1"
    );

    if (!saturn_beacon || !earth_beacon || !trappist) {
        check(false, "маяки доступны проверке состояний варпа");
        return;
    }

    sim::SpacecraftWrite& wrong_system_ship = sim::WorldGeometryFixture::active_ship_for_setup(wrong_system_simulation);
    wrong_system_ship.body.position = saturn_beacon->body.position;
    wrong_system_ship.previous_position = wrong_system_ship.body.position;
    wrong_system_ship.body.velocity = saturn_beacon->body.velocity;
    const sim::RoutePreviewResult preview = wrong_system_simulation.preview_warp_routes_to_beacon(
        earth_beacon->id
    );
    wrong_system_ship.current_system_id = trappist->id;
    const sim::WarpCommandResult wrong_system_start = preview.success
        && !preview.routes.empty()
        ? wrong_system_simulation.start_warp_route(preview.routes.front())
        : sim::WarpCommandResult{};

    check(!wrong_system_start.success,
          "маршрут нельзя запустить от маяка другой системы");

    auto docked_simulation = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(docked_simulation);
    const sim::BeaconRead* docked_saturn = find_beacon_by_name(
        docked_simulation,
        "Saturn: beacon 1"
    );
    const sim::BeaconRead* docked_earth = find_beacon_by_name(
        docked_simulation,
        "Earth: beacon 1"
    );
    sim::SpacecraftWrite& docked_ship = sim::WorldGeometryFixture::active_ship_for_setup(docked_simulation);

    if (!docked_saturn || !docked_earth) {
        check(false, "маяки доступны проверке отмены варпа");
        return;
    }

    docked_ship.body.position = docked_saturn->body.position;
    docked_ship.previous_position = docked_ship.body.position;
    docked_ship.body.velocity = docked_saturn->body.velocity;
    const sim::RoutePreviewResult docked_preview = docked_simulation.preview_warp_routes_to_beacon(
        docked_earth->id
    );
    const sim::WarpCommandResult docked_start = docked_preview.success
        && !docked_preview.routes.empty()
        ? docked_simulation.start_warp_route(docked_preview.routes.front())
        : sim::WarpCommandResult{};
    docked_ship.docking = sim::DockingReference{
        scenarios::require_lr5_solar_station(docked_simulation).id,
        0
    };
    docked_simulation.step(sim::constants::fixed_time_step, {});

    check(docked_start.success && !docked_ship.warp_drive.active(),
          "стыковка отменяет уже начатую подготовку варпа");
}

// Проверяет Солнечную систему, граф маяков и базовый варп
void test_solar_system_navigation_and_warp() {
    auto simulation = scenarios::make_lr5_simulation(42);
    const sim::WorldSystem& system = scenarios::require_lr5_solar_system(simulation);
    const sim::WorldUniverse& universe = simulation.universe();

    const sim::WorldGalaxy* galaxy = universe.galaxies.empty() ? nullptr : &universe.galaxies.front();
    const sim::WorldGalaxy* andromeda_galaxy = nullptr;

    for (const sim::WorldGalaxy& item : universe.galaxies) {
        if (item.name == "Andromeda") {
            andromeda_galaxy = &item;
        }
    }
    const auto find_system = [&](const std::string& name) -> const sim::WorldSystem* {
        if (!galaxy) {
            return nullptr;
        }

        const auto iterator = std::find_if(
            galaxy->star_systems.begin(),
            galaxy->star_systems.end(),
            [&](const sim::WorldSystem& star_system) {
                return star_system.name == name;
            }
        );

        return iterator == galaxy->star_systems.end() ? nullptr : &*iterator;
    };

    const auto find_beacon_by_name = [&](const std::string& name) -> const sim::BeaconRead* {
        for (const sim::WorldGalaxy& current_galaxy : universe.galaxies) {
            for (const sim::WorldSystem& star_system : current_galaxy.star_systems) {
                const auto iterator = std::find_if(
                    star_system.navigation_beacons.begin(),
                    star_system.navigation_beacons.end(),
                    [&](const sim::BeaconRead& beacon) {
                        return beacon.name == name;
                    }
                );

                if (iterator != star_system.navigation_beacons.end()) {
                    return &*iterator;
                }
            }
        }

        return nullptr;
    };

    const auto find_body = [&](const std::string& name) -> const sim::CelestialRead* {
        const auto iterator = std::find_if(
            system.celestial_bodies.begin(),
            system.celestial_bodies.end(),
            [&](const sim::CelestialRead& body) {
                return body.name == name;
            }
        );

        return iterator == system.celestial_bodies.end() ? nullptr : &*iterator;
    };

    const sim::CelestialRead* sun = find_body("Sun");
    const sim::CelestialRead* earth = find_body("Earth");
    const sim::CelestialRead* moon = find_body("Moon");
    const sim::CelestialRead* saturn = find_body("Saturn");
    const sim::CelestialRead* pan = find_body("Pan");
    const sim::WorldSystem* trappist_system = find_system("TRAPPIST-1");
    const sim::WorldSystem* andromeda_system = nullptr;

    if (andromeda_galaxy) {
        const auto iterator = std::find_if(
            andromeda_galaxy->star_systems.begin(),
            andromeda_galaxy->star_systems.end(),
            [](const sim::WorldSystem& star_system) {
                return star_system.name == "Andromeda Gateway";
            }
        );

        if (iterator != andromeda_galaxy->star_systems.end()) {
            andromeda_system = &*iterator;
        }
    }

    const auto find_trappist_body = [&](const std::string& name) -> const sim::CelestialRead* {
        if (!trappist_system) {
            return nullptr;
        }

        const auto iterator = std::find_if(
            trappist_system->celestial_bodies.begin(),
            trappist_system->celestial_bodies.end(),
            [&](const sim::CelestialRead& body) {
                return body.name == name;
            }
        );

        return iterator == trappist_system->celestial_bodies.end() ? nullptr : &*iterator;
    };

    const sim::CelestialRead* trappist_star = find_trappist_body("TRAPPIST-1");
    const sim::CelestialRead* trappist_b = find_trappist_body("TRAPPIST-1 b");
    const sim::CelestialRead* trappist_e = find_trappist_body("TRAPPIST-1 e");
    const sim::CelestialRead* trappist_h = find_trappist_body("TRAPPIST-1 h");

    std::size_t total_beacons = 0;

    for (const sim::WorldGalaxy& current_galaxy : universe.galaxies) {
        for (const sim::WorldSystem& star_system : current_galaxy.star_systems) {
            total_beacons += star_system.navigation_beacons.size();
        }
    }

    check(galaxy && galaxy->star_systems.size() >= 2,
          "мир содержит Солнечную систему и TRAPPIST-1");
    check(universe.galaxies.size() >= 2 && andromeda_galaxy,
          "мир содержит Млечный Путь и Андромеду");
    check(andromeda_system && andromeda_system->celestial_bodies.size() == 4
              && andromeda_system->navigation_beacons.size() == 4
              && near(andromeda_galaxy->universe_position_ly.x, 2.54e6, 1e-6),
          "Андромеда содержит демонстрационную систему, планеты и межзвездный маяк");
    check(system.celestial_bodies.size() >= 23,
          "Солнечная система содержит планеты, выбранные спутники и пояс астероидов");
    check(sun && !sun->parent_body_id && earth && earth->parent_body_id == sun->id
              && moon && moon->parent_body_id == earth->id,
          "Земля и Луна имеют правильную иерархию орбит");
    check(saturn && pan && pan->parent_body_id == saturn->id,
          "Пан задан спутником Сатурна в общей модели мира");
    check(trappist_system && trappist_system->celestial_bodies.size() == 8
              && trappist_system->navigation_beacons.size() == 8,
          "TRAPPIST-1 содержит звезду, 7 планет и 8 маяков");
    check(trappist_system && near(trappist_system->interstellar_position_ly.x, 40.5, 1e-6),
          "TRAPPIST-1 размещена на межзвездной карте в световых годах");
    check(trappist_star && !trappist_star->parent_body_id
              && trappist_b && trappist_b->parent_body_id == trappist_star->id
              && trappist_h && trappist_h->parent_body_id == trappist_star->id,
          "планеты TRAPPIST-1 вращаются вокруг своей звезды");
    check(trappist_star
              && near(trappist_star->mass, 0.0898 * scenarios::lr5_parameters::solar_mass, 1e-6)
              && near(trappist_star->radius, 0.1192 * scenarios::lr5_parameters::solar_radius, 1e-6),
          "звезда TRAPPIST-1 имеет реальный порядок массы и радиуса");
    check(trappist_b && trappist_e && trappist_h
              && near(trappist_b->orbit.semi_major_axis,
                      0.01154 * sim::constants::astronomical_unit,
                      1e-4)
              && near(trappist_e->mass, 0.692 * scenarios::lr5_parameters::earth_mass, 1e-4)
              && near(trappist_h->orbit.semi_major_axis,
                      0.06189 * sim::constants::astronomical_unit,
                      1e-4),
          "орбиты и массы планет TRAPPIST-1 заданы в реальных порядках");
    check(system.navigation_beacons.size() >= 8
              && simulation.route_graph().nodes().size() == total_beacons,
          "каждый маяк всех систем добавлен в граф маршрутов");
    check(simulation.route_graph().edges().size() == 54,
          "навигационный граф содержит 27 двусторонних связей");

    sim::RoutePlanner planner;
    const auto& nodes = simulation.route_graph().nodes();
    const sim::Route route = planner.find_route(
        simulation.route_graph(),
        nodes.front().id,
        nodes.back().id
    );

    check(route.success && route.beacon_ids.size() >= 2,
          "планировщик находит маршрут между дальними маяками");

    sim::SpacecraftWrite& ship = sim::WorldGeometryFixture::active_ship_for_setup(simulation);

    undock_active_spacecraft(simulation);

    const sim::BeaconRead* saturn_beacon = nullptr;
    const sim::BeaconRead* earth_beacon = nullptr;
    const sim::BeaconRead* mars_beacon = nullptr;
    const sim::BeaconRead* jupiter_beacon = nullptr;

    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        if (beacon.name.find("Saturn") != std::string::npos) {
            saturn_beacon = &beacon;
        }

        if (beacon.name.find("Earth") != std::string::npos) {
            earth_beacon = &beacon;
        }

        if (beacon.name.find("Mars") != std::string::npos) {
            mars_beacon = &beacon;
        }

        if (beacon.name.find("Jupiter") != std::string::npos) {
            jupiter_beacon = &beacon;
        }
    }

    check(saturn_beacon && earth_beacon && mars_beacon && jupiter_beacon,
          "у Земли, Марса, Юпитера и Сатурна есть навигационные маяки");

    const sim::BeaconRead* solar_interstellar_beacon = find_beacon_by_name(
        "Solar System: interstellar beacon 1"
    );
    const sim::BeaconRead* trappist_interstellar_beacon = find_beacon_by_name(
        "TRAPPIST-1: interstellar beacon 1"
    );
    const sim::BeaconRead* trappist_e_beacon = find_beacon_by_name(
        "TRAPPIST-1 e: beacon 1"
    );
    const sim::BeaconRead* trappist_h_beacon = find_beacon_by_name(
        "TRAPPIST-1 h: beacon 1"
    );
    const sim::BeaconRead* andromeda_interstellar_beacon = find_beacon_by_name(
        "Andromeda Gateway: interstellar beacon 1"
    );

    check(solar_interstellar_beacon && trappist_interstellar_beacon
              && trappist_e_beacon && trappist_h_beacon
              && andromeda_interstellar_beacon,
          "межзвездные и внутренние маяки TRAPPIST-1 существуют в общей сети");
    check(solar_interstellar_beacon
              && solar_interstellar_beacon->type
                  == sim::NavigationBeaconType::Interstellar
              && trappist_interstellar_beacon
              && trappist_interstellar_beacon->type
                  == sim::NavigationBeaconType::Interstellar,
          "межзвёздные маяки имеют явный тип и не определяются по имени");

    if (!saturn_beacon || !earth_beacon || !mars_beacon || !jupiter_beacon
        || !solar_interstellar_beacon || !trappist_interstellar_beacon
        || !trappist_e_beacon || !trappist_h_beacon
        || !andromeda_interstellar_beacon) {
        return;
    }

    const sim::RouteNode* earth_node = simulation.route_graph().find_node_by_beacon(
        earth_beacon->id
    );
    const sim::RouteNode* saturn_node = simulation.route_graph().find_node_by_beacon(
        saturn_beacon->id
    );
    const std::vector<sim::Route> earth_to_saturn = earth_node && saturn_node
        ? planner.find_routes(
            simulation.route_graph(),
            earth_node->id,
            saturn_node->id,
            sim::RouteCostMode::Balanced,
            8
        )
        : std::vector<sim::Route>{};
    const auto has_path = [&](const std::vector<std::uint32_t>& path) {
        return std::any_of(
            earth_to_saturn.begin(),
            earth_to_saturn.end(),
            [&](const sim::Route& route) {
                return route.beacon_ids == path;
            }
        );
    };

    check(earth_node && saturn_node && earth_to_saturn.size() == 3,
          "между Землей и Сатурном найдено ровно 3 простых маршрута");
    check(has_path({earth_beacon->id, saturn_beacon->id}),
          "прямой маршрут Земля-Сатурн присутствует");
    check(has_path({earth_beacon->id, mars_beacon->id, saturn_beacon->id}),
          "маршрут Земля-Марс-Сатурн присутствует");
    check(has_path({earth_beacon->id, mars_beacon->id,
                    jupiter_beacon->id, saturn_beacon->id}),
          "маршрут Земля-Марс-Юпитер-Сатурн присутствует");

    const std::vector<sim::Route> fast_routes = planner.find_routes(
        simulation.route_graph(),
        earth_node->id,
        saturn_node->id,
        sim::RouteCostMode::Fast,
        1
    );
    const std::vector<sim::Route> safe_routes = planner.find_routes(
        simulation.route_graph(),
        earth_node->id,
        saturn_node->id,
        sim::RouteCostMode::Safe,
        1
    );

    check(!fast_routes.empty() && !safe_routes.empty()
              && fast_routes.front().beacon_ids != safe_routes.front().beacon_ids,
          "быстрый и безопасный режимы могут выбирать разные маршруты");

    const sim::RouteNode* solar_interstellar_node = simulation.route_graph().find_node_by_beacon(
        solar_interstellar_beacon->id
    );
    const sim::RouteNode* trappist_interstellar_node = simulation.route_graph().find_node_by_beacon(
        trappist_interstellar_beacon->id
    );
    const sim::RouteNode* trappist_e_node = simulation.route_graph().find_node_by_beacon(
        trappist_e_beacon->id
    );
    const sim::RouteNode* andromeda_interstellar_node = simulation.route_graph().find_node_by_beacon(
        andromeda_interstellar_beacon->id
    );
    const std::vector<sim::Route> saturn_to_trappist = saturn_node && trappist_e_node
        ? planner.find_routes(
            simulation.route_graph(),
            saturn_node->id,
            trappist_e_node->id,
            sim::RouteCostMode::Balanced,
            5
        )
        : std::vector<sim::Route>{};
    const auto route_contains_beacon = [](const sim::Route& route, std::uint32_t beacon_id) {
        return std::find(
            route.beacon_ids.begin(),
            route.beacon_ids.end(),
            beacon_id
        ) != route.beacon_ids.end();
    };
    const auto is_solar_trappist_edge = [&](const sim::RouteEdge& edge) {
        if (!solar_interstellar_node || !trappist_interstellar_node) {
            return false;
        }

        return (edge.from_node_id == solar_interstellar_node->id
                && edge.to_node_id == trappist_interstellar_node->id)
            || (edge.from_node_id == trappist_interstellar_node->id
                && edge.to_node_id == solar_interstellar_node->id);
    };
    const auto interstellar_edge = std::find_if(
        simulation.route_graph().edges().begin(),
        simulation.route_graph().edges().end(),
        is_solar_trappist_edge
    );
    const auto is_solar_andromeda_edge = [&](const sim::RouteEdge& edge) {
        if (!solar_interstellar_node || !andromeda_interstellar_node) {
            return false;
        }

        return (edge.from_node_id == solar_interstellar_node->id
                && edge.to_node_id == andromeda_interstellar_node->id)
            || (edge.from_node_id == andromeda_interstellar_node->id
                && edge.to_node_id == solar_interstellar_node->id);
    };
    const auto intergalactic_edge = std::find_if(
        simulation.route_graph().edges().begin(),
        simulation.route_graph().edges().end(),
        is_solar_andromeda_edge
    );

    check(solar_interstellar_node && trappist_interstellar_node && trappist_e_node
              && interstellar_edge != simulation.route_graph().edges().end()
              && interstellar_edge->type == sim::RouteEdgeType::Interstellar
              && near(interstellar_edge->distance_light_years, 40.5, 1e-6),
          "Солнечная система и TRAPPIST-1 соединены межзвездным ребром 40.5 ly");
    check(andromeda_interstellar_node
              && intergalactic_edge != simulation.route_graph().edges().end()
              && intergalactic_edge->type == sim::RouteEdgeType::Intergalactic
              && near(intergalactic_edge->distance_light_years, 2.54e6, 1e-6),
          "Солнечная система и Андромеда соединены межгалактическим ребром 2.54 Mly");

    check(!saturn_to_trappist.empty()
              && route_contains_beacon(saturn_to_trappist.front(), solar_interstellar_beacon->id)
              && route_contains_beacon(saturn_to_trappist.front(),
                                       trappist_interstellar_beacon->id),
          "маршрут от Сатурна к TRAPPIST-1 проходит через межзвездные маяки");

    auto interstellar_simulation = scenarios::make_lr5_simulation(42);
    undock_active_spacecraft(interstellar_simulation);

    sim::SpacecraftWrite& interstellar_ship = sim::WorldGeometryFixture::active_ship_for_setup(interstellar_simulation);
    const sim::BeaconRead* interstellar_saturn = interstellar_simulation.find_beacon(
        saturn_beacon->id
    );
    const sim::BeaconRead* interstellar_target = interstellar_simulation.find_beacon(
        trappist_e_beacon->id
    );
    const sim::BeaconRead* interstellar_exit = interstellar_simulation.find_beacon(
        trappist_interstellar_beacon->id
    );

    if (interstellar_saturn && interstellar_target) {
        interstellar_ship.body.position = interstellar_saturn->body.position;
        interstellar_ship.previous_position = interstellar_ship.body.position;
        interstellar_ship.body.velocity = interstellar_saturn->body.velocity;
    }

    const sim::RoutePreviewResult interstellar_preview =
        interstellar_simulation.preview_warp_routes_to_beacon(trappist_e_beacon->id);
    const sim::WarpCommandResult interstellar_start = interstellar_preview.success
        && !interstellar_preview.routes.empty()
        ? interstellar_simulation.start_warp_route(interstellar_preview.routes.front())
        : sim::WarpCommandResult{};

    const auto interstellar_tick_limit = !interstellar_preview.routes.empty()
        ? static_cast<int>((interstellar_preview.routes.front().total_estimated_time
            + 30.0 * interstellar_preview.routes.front().legs.size()) * travel::ticks_per_second)
        : 0;
    for (int step = 0; step < interstellar_tick_limit
         && interstellar_simulation.active_star_system().name != "TRAPPIST-1"; step++) {
        interstellar_simulation.step(sim::constants::fixed_time_step, {});
    }

    check(interstellar_target && interstellar_preview.success && interstellar_start.success
              && interstellar_simulation.active_star_system().name == "TRAPPIST-1",
          "варп-прыжок переводит активную область из Солнечной системы в TRAPPIST-1");
    check(interstellar_exit
              && (interstellar_ship.body.position - interstellar_exit->body.position).length()
                  <= interstellar_exit->safe_exit_radius + 100.0,
          "после межзвездного перехода корабль находится рядом с маяком новой системы");

    ship.body.position = saturn_beacon->body.position;
    ship.previous_position = ship.body.position;
    ship.body.velocity = saturn_beacon->body.velocity;

    const sim::Vec2 position_before_preview = ship.body.position;
    const sim::RoutePreviewResult preview = simulation.preview_warp_routes_to_beacon(
        earth_beacon->id
    );

    check(preview.success && !preview.routes.empty()
              && ship.warp_drive.execution.state == sim::WarpState::Idle
              && (ship.body.position - position_before_preview).length() < 1e-6,
          "предпросмотр маршрута не запускает варп и не перемещает корабль");

    const sim::WarpCommandResult start = simulation.start_warp_route(
        preview.routes.front()
    );

    check(start.success && ship.warp_drive.execution.state == sim::WarpState::Preparing,
          "подтвержденный маршрут запускает варп из зоны маяка");

    const std::uint32_t next_beacon_id = preview.routes.front().beacon_ids[1];
    const sim::BeaconRead* next_beacon = simulation.find_beacon(next_beacon_id);

    const auto local_tick_limit = !preview.routes.empty() && !preview.routes.front().legs.empty()
        ? preview.routes.front().legs.front().quote.metrics.duration + 30 * travel::ticks_per_second
        : 0;
    for (travel::Tick step = 0; step < local_tick_limit && ship.warp_drive.execution.current_route_index == 0; step++) {
        simulation.step(sim::constants::fixed_time_step, {});
    }

    check(next_beacon && ship.warp_drive.execution.current_route_index > 0
              && (ship.body.position - next_beacon->body.position).length()
                  <= next_beacon->safe_exit_radius + 100.0,
          "после фазы Transit корабль появляется у следующего маяка маршрута");
}

} // namespace

// Запускает все проверки
int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--travel-only") {
        test_warp_state_validation();
        test_solar_system_navigation_and_warp();
        return failure_count == 0 ? 0 : 1;
    }
    test_velocity_verlet_orbits();
    test_pan_motion_and_step_determinism();
    test_orbital_stability_end_to_end();
    test_pan_gravity_toggle_regression();
    test_stationkeeping_and_undocked_ship();
    test_docking_and_undocking_conservation();
    test_dock_undock_roundtrip_conservation();
    test_station_center_of_mass();
    test_undocking_geometry_and_station_rotation();
    test_soft_capture_and_tab_isolation();
    test_railgun_relative_guidance();
    test_reverse_thrust_for_existing_ships();
    test_asteroid_volume_and_shield();
    test_compound_collision_and_survivability();
    test_spacecraft_asteroid_continuous_collision();
    test_battleship_impact_and_step_determinism();
    test_static_asteroid_release_and_stable_contact();
    test_docking_corridor_collision_masks();
    test_battleship_parameters_and_weapons();
    test_missile_hits_enemy_but_not_owner();
    test_celestial_collision_and_camera();
    test_scene_and_names();
    test_multi_system_local_scenes();
    test_system_gravity_and_celestial_collisions();
    test_background_system_updates_and_warp_isolation();
    test_warp_state_validation();
    test_solar_system_navigation_and_warp();

    if (failure_count == 0) {
        std::cout << "All physics tests passed.\n";
        return 0;
    }

    std::cerr << failure_count << " test(s) failed.\n";
    return 1;
}
