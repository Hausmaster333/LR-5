#include "sim/Simulation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace sim {

// Возвращает случайное число из диапазона
static double random_range(std::mt19937& random, double minimum, double maximum) {
    return std::uniform_real_distribution<double>(minimum, maximum)(random);
}

// Создает Сатурн и Пан
void Simulation::initialize_gravity_sources() {
    // Получаем угловую скорость двухтельной системы
    const double gravitational_parameter = constants::gravitational_constant
        * (constants::saturn_mass + constants::pan_mass);

    pan_angular_velocity = std::sqrt(
        gravitational_parameter
        / std::pow(constants::pan_orbital_radius, 3.0)
    );

    // Добавляем Сатурн и Пан в список источников
    gravity_sources.push_back({
        "Сатурн",
        saturn_position_at(0.0),
        saturn_velocity_at(0.0),
        saturn_position_at(0.0),
        constants::saturn_mass,
        constants::saturn_mean_radius,
        true
    });

    gravity_sources.push_back({
        "Пан",
        pan_position_at(0.0),
        pan_velocity_at(0.0),
        pan_position_at(0.0),
        constants::pan_mass,
        constants::pan_mean_radius,
        true
    });
}

// Создает станцию и ее порты
void Simulation::initialize_station() {
    station_state = {};
    station_state.id = next_id();
    station_state.current_system_id = solar_system_id;
    station_state.target_orbital_radius = constants::pan_orbital_radius;
    station_state.target_phase_offset = 206'000.0 / constants::pan_orbital_radius;

    // Ставим станцию на круговую орбиту со сдвигом от Пана
    const double station_angle = station_state.target_phase_offset;
    const sim::Vec2 relative_position = {
        constants::pan_orbital_radius * std::cos(station_angle),
        constants::pan_orbital_radius * std::sin(station_angle)
    };
    const sim::Vec2 structural_position = saturn_position_at(0.0) + relative_position;

    station_state.body.position = structural_position;
    station_state.body.velocity = saturn_velocity_at(0.0)
        + sim::perpendicular(relative_position) * pan_angular_velocity;
    station_state.body.mass = station_state.base_mass();
    station_state.body.inertia = station_state.body.mass * (
        station_state.width * station_state.width
        + station_state.height * station_state.height
    ) / 12.0;
    station_state.previous_position = station_state.body.position;

    // Описываем форму станции набором кругов
    station_state.colliders = {
        {{0.0, 0.0}, 260.0},
        {{-330.0, 0.0}, 235.0},
        {{330.0, 0.0}, 235.0},
        {{-360.0, -250.0}, 145.0},
        {{-360.0, 250.0}, 145.0},
        {{360.0, -250.0}, 145.0},
        {{360.0, 250.0}, 145.0},
        {{-640.0, -200.0}, 50.0},
        {{-640.0, 190.0}, 50.0},
        {{600.0, -200.0}, 50.0},
        {{600.0, 190.0}, 50.0},
        {{-15.0, -310.0}, 55.0},
        {{-15.0, 310.0}, 55.0}
    };

    // Задаем координаты и направления доков
    station_state.ports = {
        {0, "S-1", DockClass::Small, {-680.0, -195.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
        {1, "S-2", DockClass::Small, {-680.0, 195.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
        {2, "S-3", DockClass::Small, {-140.0, -250.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
        {3, "S-4", DockClass::Small, {95.0, -250.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
        {4, "S-5", DockClass::Small, {-140.0, 240.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
        {5, "S-6", DockClass::Small, {103.0, 240.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
        {6, "M-1", DockClass::Medium, {-630.0, -7.0}, {-1.0, 0.0}, 250.0, 60.0, 300.0, {}},
        {7, "M-2", DockClass::Medium, {-18.0, 340.0}, {0.0, 1.0}, 250.0, 60.0, 300.0, {}},
        {8, "M-3", DockClass::Medium, {-18.0, -330.0}, {0.0, -1.0}, 250.0, 60.0, 300.0, {}},
        {9, "H-1", DockClass::Heavy, {680.0, 0.0}, {1.0, 0.0}, 1'000.0, 180.0, 900.0, {}}
    };
}

// Создает начальные корабли
void Simulation::initialize_spacecrafts() {
    // Создаем корабли в порядке их начальных доков
    initialize_interceptor();
    initialize_medium_cruiser();
    initialize_heavy_battleship();

    // Пересчитываем общую массу и положение системы
    update_station_composite_properties(false);
    update_docked_ships();
}

// Создает перехватчик
void Simulation::initialize_interceptor() {
    Spacecraft ship;

    // Задаем корпус, двигатели и начальный док
    ship.id = next_id();
    ship.current_system_id = solar_system_id;
    ship.name = "INTERCEPTOR";
    ship.bounding_radius = 16.0;
    ship.colliders = {{{-5.0, 0.0}, 9.0}, {{7.0, 0.0}, 7.0}};
    ship.homing_missile = {
        400.0, 210.0, 30'000.0, 300.0, 2.0, 10'000.0,
        constants::pi, 30.0, false
    };
    ship.engines = {
        {"Central", EngineRole::Main, {-11.4, 0.0}, 700'000.0, 450.0, 0.0, 15.0 * constants::pi / 180.0},
        {"Left", EngineRole::Left, {-11.2, 4.5}, 160'000.0, 450.0},
        {"Right", EngineRole::Right, {-11.2, -4.5}, 160'000.0, 450.0}
    };
    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();
    ship.docked_port = 2;

    spacecraft_list.push_back(ship);
    active_spacecraft_id = ship.id;
    station_state.ports[2].occupied_ship = ship.id;
}

// Создает средний крейсер
void Simulation::initialize_medium_cruiser() {
    Spacecraft ship;

    // Настраиваем массу, вооружение и коллайдеры крейсера
    ship.id = next_id();
    ship.current_system_id = solar_system_id;
    ship.spacecraft_class = SpacecraftClass::MediumCruiser;
    ship.name = "MEDIUM CRUISER";
    ship.length = 250.0;
    ship.width = 100.0;
    ship.dry_mass = 12.0e6;
    ship.fuel_mass = 8.0e6;
    ship.maximum_fuel_mass = 8.0e6;
    ship.standard_ammo = 40;
    ship.homing_ammo = 24;
    ship.railgun_ammo = 300;
    ship.hit_points = 1'000.0;
    ship.maximum_hit_points = 1'000.0;
    ship.impact_energy_per_hit_point = 100.0e6;
    ship.bounding_radius = 130.0;
    ship.radar_range = 25'000.0;
    ship.target_acquisition_range = 15'000.0;
    ship.homing_missile = {
        400.0, 210.0, 30'000.0, 300.0, 2.0, 25'000.0,
        constants::pi, 30.0, false
    };
    ship.colliders = {
        {{-75.0, 0.0}, 48.0},
        {{10.0, 0.0}, 46.0},
        {{85.0, 0.0}, 30.0}
    };
    ship.engines = {
        {"Main upper", EngineRole::Main, {-97.0, 9.5}, 6.0e6, 480.0},
        {"Main lower", EngineRole::Main, {-97.0, -8.5}, 6.0e6, 480.0},
        {"Left upper", EngineRole::Left, {-97.0, 40.5}, 2.0e6, 480.0},
        {"Left lower", EngineRole::Left, {-97.0, 27.5}, 2.0e6, 480.0},
        {"Right upper", EngineRole::Right, {-97.0, -27.0}, 2.0e6, 480.0},
        {"Right lower", EngineRole::Right, {-97.0, -40.0}, 2.0e6, 480.0}
    };
    ship.turrets = {{{-10.0, 21.0}}, {{-10.0, -21.0}}};
    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();
    ship.docked_port = 7;

    spacecraft_list.push_back(ship);
    station_state.ports[7].occupied_ship = ship.id;
}

// Создает тяжелый линкор
void Simulation::initialize_heavy_battleship() {
    Spacecraft ship;

    // Настраиваем тяжелый линкор и его вооружение
    ship.id = next_id();
    ship.current_system_id = solar_system_id;
    ship.spacecraft_class = SpacecraftClass::HeavyBattleship;
    ship.name = "HEAVY BATTLESHIP";
    ship.length = 800.0;
    ship.width = 320.0;
    ship.dry_mass = 2.2e9;
    ship.fuel_mass = 1.1e9;
    ship.maximum_fuel_mass = 1.1e9;
    ship.standard_ammo = 80;
    ship.homing_ammo = 48;
    ship.railgun_ammo = 1'200;
    ship.hit_points = 5'000.0;
    ship.maximum_hit_points = 5'000.0;
    ship.impact_energy_per_hit_point = 5.0e9;
    ship.bounding_radius = 430.0;
    ship.radar_range = 60'000.0;
    ship.target_acquisition_range = 40'000.0;
    ship.standard_missile = {
        20'000.0, 12'000.0, 4.0e6, 450.0, 4.0, 0.0,
        45.0 * constants::pi / 180.0, 90.0, true
    };
    ship.homing_missile = {
        35'000.0, 23'000.0, 7.0e6, 480.0, 6.0, 60'000.0,
        45.0 * constants::pi / 180.0, 120.0, true
    };
    ship.railgun = {5'000.0, 6'000.0, 2.5, 20.0, 1.0};
    ship.colliders = {
        {{-260.0, 0.0}, 145.0},
        {{-60.0, 0.0}, 155.0},
        {{155.0, 0.0}, 125.0},
        {{315.0, 0.0}, 72.0}
    };
    ship.engines = {
        {"Main center", EngineRole::Main, {-355.0, 0.0}, 300.0e6, 650.0,
         0.0, 5.0 * constants::pi / 180.0, false, 0.0, true, false, 0.20},
        {"Main upper", EngineRole::Main, {-350.0, 40.0}, 300.0e6, 650.0,
         0.0, 0.0, false, 0.0, true, false, 0.20},
        {"Main lower", EngineRole::Main, {-350.0, -40.0}, 300.0e6, 650.0,
         0.0, 0.0, false, 0.0, true, false, 0.20},
        {"Auxiliary left", EngineRole::Left, {-355.0, 95.0}, 100.0e6, 650.0,
         0.0, 0.0, false, 0.0, true, false, 0.20},
        {"Auxiliary right", EngineRole::Right, {-355.0, -95.0}, 100.0e6, 650.0,
         0.0, 0.0, false, 0.0, true, false, 0.20}
    };
    ship.turrets = {
        {{-80.0, 108.0}},
        {{-80.0, -108.0}},
        {{120.0, 82.0}},
        {{120.0, -82.0}}
    };
    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();
    ship.docked_port = 9;

    spacecraft_list.push_back(ship);
    station_state.ports[9].occupied_ship = ship.id;
}

// Создает начальное поле астероидов
void Simulation::generate_asteroids() {
    // Создаем поровну астероидов каждого типа
    for (int index = 0; index < 20; index++) {
        spawn_asteroid(
            AsteroidMotion::Static,
            active_spacecraft().body.position,
            2'200.0,
            8'000.0
        );
        spawn_asteroid(
            AsteroidMotion::Inertial,
            active_spacecraft().body.position,
            2'200.0,
            8'000.0
        );
        spawn_asteroid(
            AsteroidMotion::Gravitating,
            active_spacecraft().body.position,
            2'200.0,
            8'000.0
        );
    }
}

// Создает случайный астероид
void Simulation::spawn_asteroid(
    AsteroidMotion motion,
    const sim::Vec2& anchor,
    double minimum_distance,
    double maximum_distance
) {
    Asteroid asteroid;

    // Случайно выбираем размер, плотность и внешний вид
    asteroid.id = next_id();
    asteroid.current_system_id = active_star_system_id;
    asteroid.motion = motion;
    asteroid.radius = random_range(random_generator, 7.0, 22.0);
    asteroid.density = random_range(random_generator, 700.0, 3'000.0);
    asteroid.geometry_seed = random_generator();

    // Ищем свободную точку вне щита станции
    for (int attempt = 0; attempt < 32; attempt++) {
        const double angle = random_range(random_generator, 0.0, 2.0 * constants::pi);
        const double distance = random_range(
            random_generator,
            minimum_distance,
            maximum_distance
        );

        asteroid.body.position = anchor
            + sim::Vec2{std::cos(angle), std::sin(angle)} * distance;

        const double station_distance = station_state.current_system_id
            == asteroid.current_system_id
            ? (asteroid.body.position - station_state.structural_origin()).length()
            : std::numeric_limits<double>::max();

        if (station_distance > station_state.shield_radius + asteroid.radius + 50.0) {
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
        random_generator,
        -constants::pi,
        constants::pi
    );
    asteroid.body.angular_velocity = random_range(random_generator, -0.25, 0.25);
    // Основой служит локальная круговая орбитальная скорость
    const CelestialBody* parent = dominant_celestial_body_at(
        asteroid.current_system_id,
        asteroid.body.position,
        simulation_time
    );

    if (parent) {
        asteroid.orbit_parent_body_id = parent->id;
        asteroid.orbital_anchor = asteroid.body.position
            - physical_celestial_position_at(
                asteroid.current_system_id,
                parent->id,
                simulation_time
            );
    }

    asteroid.body.velocity = circular_orbit_velocity_for_system_at(
        asteroid.current_system_id,
        asteroid.body.position
    );

    if (motion != AsteroidMotion::Static) {
        // Подвижным астероидам добавляем случайную относительную скорость
        const double velocity_angle = random_range(
            random_generator,
            0.0,
            2.0 * constants::pi
        );

        asteroid.body.velocity += sim::Vec2{
            std::cos(velocity_angle),
            std::sin(velocity_angle)
        } * random_range(random_generator, 8.0, 45.0);
    }

    asteroid.previous_position = asteroid.body.position;
    asteroid.anchor_time = simulation_time;
    asteroid_list.push_back(asteroid);
}

// Поддерживает поле астероидов у камеры
void Simulation::maintain_asteroid_field(
    sim::Vec2 camera_position,
    double visible_world_radius
) {
    // На дальнем обзоре поле не пополняем
    if (visible_world_radius > 8'000.0) {
        return;
    }

    if (simulation_time - last_asteroid_maintenance_time < 0.5) {
        return;
    }

    last_asteroid_maintenance_time = simulation_time;

    // Удаляем только дальние и незащищенные цели
    asteroid_list.erase(
        std::remove_if(
            asteroid_list.begin(),
            asteroid_list.end(),
            [&](const Asteroid& asteroid) {
                return asteroid.current_system_id == active_star_system_id
                    && !asteroid_is_protected(asteroid.id)
                    && (asteroid.body.position - camera_position).length() > 25'000.0;
            }
        ),
        asteroid_list.end()
    );

    // Считаем астероиды рядом с камерой
    std::size_t local_count = 0;

    for (const Asteroid& asteroid : asteroid_list) {
        if (asteroid.current_system_id == active_star_system_id
            && (asteroid.body.position - camera_position).length() <= 12'000.0) {
            local_count++;
        }
    }

    const std::size_t system_count = static_cast<std::size_t>(std::count_if(
        asteroid_list.begin(),
        asteroid_list.end(),
        [&](const Asteroid& asteroid) {
            return asteroid.current_system_id == active_star_system_id;
        }
    ));

    // Ограничиваем пополнение плотностью, общим лимитом и четырьмя объектами
    const std::size_t required = local_count < constants::target_asteroid_population
        ? constants::target_asteroid_population - local_count
        : 0;
    const std::size_t available = system_count < constants::maximum_asteroid_population
        ? constants::maximum_asteroid_population - system_count
        : 0;
    const std::size_t count = std::min<std::size_t>({4, required, available});
    const double minimum = clamp(visible_world_radius + 250.0, 2'200.0, 8'000.0);

    // Чередуем тип движения новых астероидов
    for (std::size_t index = 0; index < count; index++) {
        constexpr std::array asteroid_motions{
            AsteroidMotion::Static,
            AsteroidMotion::Inertial,
            AsteroidMotion::Gravitating
        };

        spawn_asteroid(
            asteroid_motions[next_entity_id % asteroid_motions.size()],
            camera_position,
            minimum,
            std::min(12'000.0, minimum + 4'000.0)
        );
    }
}

} // namespace sim
