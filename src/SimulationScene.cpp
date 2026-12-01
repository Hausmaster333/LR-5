#include "sim/Simulation.hpp"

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

// Ищет порт станции по имени; отсутствие порта — ошибка конфигурации сцены
static DockingPort& require_port_by_name(OrbitalStation& station, const char* name) {
    const auto iterator = std::find_if(
        station.ports.begin(),
        station.ports.end(),
        [name](const DockingPort& port) { return port.name == name; }
    );

    if (iterator == station.ports.end()) {
        throw std::runtime_error(
            "Station '" + station.name + "' has no docking port '" + name + "'"
        );
    }

    return *iterator;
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

// Создает станцию выбранного класса в заданной системе
OrbitalStation Simulation::create_station(
    StationClass station_class,
    std::uint32_t system_id,
    std::uint32_t parent_body_id,
    const Orbit& orbit
) {
    OrbitalStation station;
    station.id = next_id();
    station.station_class = station_class;
    station.current_system_id = system_id;
    station.orbit_parent_body_id = parent_body_id;
    station.target_orbit = orbit;

    if (station_class == StationClass::SaturnComplex) {
        station.name = "Saturn Orbital Complex";
        station.width = 1'400.0;
        station.height = 800.0;
        station.dry_mass = 12.0e9;
        station.stationkeeping_fuel_mass = 1.0e9;
        station.shield_radius = 1'800.0;
        station.colliders = {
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
        station.ports = {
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
    } else if (station_class == StationClass::TrappistResearch) {
        station.name = "TRAPPIST-1 E Research Complex";
        station.width = 1'000.0;
        station.height = 600.0;
        station.dry_mass = 6.0e9;
        station.stationkeeping_fuel_mass = 0.6e9;
        station.shield_radius = 1'400.0;
        station.colliders = {
            {{-260.0, 0.0}, 170.0}, {{0.0, 0.0}, 210.0},
            {{250.0, 0.0}, 165.0}, {{0.0, 220.0}, 95.0},
            {{0.0, -220.0}, 95.0}
        };
        station.ports = {
            {0, "S-1", DockClass::Small, {-480.0, 160.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {1, "S-2", DockClass::Small, {-480.0, -160.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {2, "S-3", DockClass::Small, {0.0, 290.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
            {3, "S-4", DockClass::Small, {0.0, -290.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
            {4, "M-1", DockClass::Medium, {490.0, 0.0}, {1.0, 0.0}, 250.0, 60.0, 300.0, {}},
            {5, "M-2", DockClass::Medium, {-490.0, 0.0}, {-1.0, 0.0}, 250.0, 60.0, 300.0, {}}
        };
    } else {
        station.name = "Andromeda Gateway Bastion";
        station.width = 2'000.0;
        station.height = 1'100.0;
        station.dry_mass = 30.0e9;
        station.stationkeeping_fuel_mass = 3.0e9;
        station.shield_radius = 2'800.0;
        station.colliders = {
            {{-600.0, 0.0}, 320.0}, {{-250.0, 0.0}, 390.0},
            {{170.0, 0.0}, 410.0}, {{590.0, 0.0}, 300.0},
            {{-150.0, 420.0}, 150.0}, {{-150.0, -420.0}, 150.0}
        };
        station.ports = {
            {0, "S-1", DockClass::Small, {-950.0, 300.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {1, "S-2", DockClass::Small, {-950.0, -300.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {2, "S-3", DockClass::Small, {-150.0, 540.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
            {3, "S-4", DockClass::Small, {-150.0, -540.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
            {4, "M-1", DockClass::Medium, {350.0, 540.0}, {0.0, 1.0}, 250.0, 60.0, 300.0, {}},
            {5, "M-2", DockClass::Medium, {350.0, -540.0}, {0.0, -1.0}, 250.0, 60.0, 300.0, {}},
            {6, "H-1", DockClass::Heavy, {990.0, 0.0}, {1.0, 0.0}, 1'000.0, 180.0, 900.0, {}}
        };
    }

    const StarSystem* system = find_star_system(system_id);
    const CelestialBody* parent = system
        ? find_celestial_body(*system, parent_body_id)
        : nullptr;
    const double parent_mass = parent ? parent->mass : 0.0;

    station.body.position = physical_celestial_position_at(system_id, parent_body_id, 0.0)
        + OrbitalMotionSystem::orbit_position(orbit, parent_mass, 0.0);
    station.body.velocity = physical_celestial_velocity_at(system_id, parent_body_id, 0.0)
        + OrbitalMotionSystem::orbit_velocity(orbit, parent_mass, 0.0);
    station.body.mass = station.base_mass();
    station.body.inertia = station.body.mass * (
        station.width * station.width + station.height * station.height
    ) / 12.0;
    station.previous_position = station.body.position;
    return station;
}

// Создает станции всех локальных систем
void Simulation::initialize_stations() {
    station_list.clear();

    const auto system_and_body = [&](const std::string& system_name,
                                     const std::string& body_name) {
        for (const Galaxy& galaxy : universe_state.galaxies) {
            for (const StarSystem& system : galaxy.star_systems) {
                if (system.name != system_name) {
                    continue;
                }

                for (const CelestialBody& body : system.celestial_bodies) {
                    if (body.name == body_name) {
                        return std::pair{system.id, body.id};
                    }
                }
            }
        }

        return std::pair<std::uint32_t, std::uint32_t>{0, 0};
    };

    const auto trappist = system_and_body("TRAPPIST-1", "TRAPPIST-1 e");
    const auto andromeda = system_and_body("Andromeda Gateway", "Andromeda Gateway c");

    Orbit saturn_orbit;
    saturn_orbit.semi_major_axis = constants::pan_orbital_radius;
    saturn_orbit.initial_true_anomaly = 206'000.0 / constants::pan_orbital_radius;
    station_list.push_back(create_station(
        StationClass::SaturnComplex,
        solar_system_id,
        saturn_body_id,
        saturn_orbit
    ));

    Orbit trappist_orbit;
    trappist_orbit.semi_major_axis = 40.0e6;
    trappist_orbit.eccentricity = 0.002;
    trappist_orbit.initial_true_anomaly = 0.8;
    station_list.push_back(create_station(
        StationClass::TrappistResearch,
        trappist.first,
        trappist.second,
        trappist_orbit
    ));

    Orbit andromeda_orbit;
    andromeda_orbit.semi_major_axis = 120.0e6;
    andromeda_orbit.eccentricity = 0.005;
    andromeda_orbit.initial_true_anomaly = 2.1;
    station_list.push_back(create_station(
        StationClass::AndromedaBastion,
        andromeda.first,
        andromeda.second,
        andromeda_orbit
    ));
}

// Создает начальные корабли
void Simulation::initialize_spacecrafts() {
    // Создаем корабли в порядке их начальных доков
    initialize_interceptor();
    initialize_medium_cruiser();
    initialize_heavy_battleship();
    initialize_trappist_cruiser();
    initialize_andromeda_battleship();

    for (OrbitalStation& station : station_list) {
        update_station_composite_properties(station, false);
    }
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

    // Привязываем перехватчик к малому порту S-3 по имени
    DockingPort& port = require_port_by_name(solar_station(), "S-3");
    ship.docking = DockingReference{solar_station().id, port.id};

    spacecraft_list.push_back(ship);
    active_spacecraft_id = ship.id;
    port.occupied_ship = ship.id;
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

    // Привязываем крейсер к среднему порту M-2 по имени
    DockingPort& port = require_port_by_name(solar_station(), "M-2");
    ship.docking = DockingReference{solar_station().id, port.id};

    spacecraft_list.push_back(ship);
    port.occupied_ship = ship.id;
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

    // Привязываем линкор к тяжелому порту H-1 по имени
    DockingPort& port = require_port_by_name(solar_station(), "H-1");
    ship.docking = DockingReference{solar_station().id, port.id};

    spacecraft_list.push_back(ship);
    port.occupied_ship = ship.id;
}

// Добавляет исследовательский крейсер TRAPPIST-1
void Simulation::initialize_trappist_cruiser() {
    const auto template_iterator = std::find_if(
        spacecraft_list.begin(),
        spacecraft_list.end(),
        [](const Spacecraft& ship) {
            return ship.spacecraft_class == SpacecraftClass::MediumCruiser;
        }
    );
    const auto station_iterator = std::find_if(
        station_list.begin(),
        station_list.end(),
        [](const OrbitalStation& station) {
            return station.station_class == StationClass::TrappistResearch;
        }
    );

    if (template_iterator == spacecraft_list.end()
        || station_iterator == station_list.end()) {
        return;
    }

    Spacecraft ship = *template_iterator;
    ship.id = next_id();
    ship.name = "TRAPPIST RESEARCH CRUISER";
    ship.current_system_id = station_iterator->current_system_id;
    ship.selected_target.reset();
    ship.warp_drive = {};

    // Привязываем крейсер к среднему порту M-1 по имени
    DockingPort& port = require_port_by_name(*station_iterator, "M-1");
    ship.docking = DockingReference{station_iterator->id, port.id};
    ship.docking_assist.reset();
    port.occupied_ship = ship.id;
    spacecraft_list.push_back(ship);
}

// Добавляет линкор охраны Andromeda Gateway
void Simulation::initialize_andromeda_battleship() {
    const auto template_iterator = std::find_if(
        spacecraft_list.begin(),
        spacecraft_list.end(),
        [](const Spacecraft& ship) {
            return ship.spacecraft_class == SpacecraftClass::HeavyBattleship;
        }
    );
    const auto station_iterator = std::find_if(
        station_list.begin(),
        station_list.end(),
        [](const OrbitalStation& station) {
            return station.station_class == StationClass::AndromedaBastion;
        }
    );

    if (template_iterator == spacecraft_list.end()
        || station_iterator == station_list.end()) {
        return;
    }

    Spacecraft ship = *template_iterator;
    ship.id = next_id();
    ship.name = "ANDROMEDA GUARD BATTLESHIP";
    ship.current_system_id = station_iterator->current_system_id;
    ship.selected_target.reset();
    ship.warp_drive = {};

    // Привязываем линкор к тяжелому порту H-1 по имени
    DockingPort& port = require_port_by_name(*station_iterator, "H-1");
    ship.docking = DockingReference{station_iterator->id, port.id};
    ship.docking_assist.reset();
    port.occupied_ship = ship.id;
    spacecraft_list.push_back(ship);
}

// Создает начальное поле астероидов
void Simulation::generate_asteroids() {
    for (const OrbitalStation& station : station_list) {
        generate_asteroids_for_system(
            station.current_system_id,
            station.structural_origin()
        );
    }
}

// Создает начальное поле по профилю звездной системы
void Simulation::generate_asteroids_for_system(
    std::uint32_t system_id,
    const Vec2& anchor
) {
    const StarSystem* system = find_star_system(system_id);

    if (!system) {
        return;
    }

    const AsteroidFieldProfile& profile = system->asteroid_field;
    const OrbitalStation* station = find_nearest_station(system_id, anchor);
    const double shield_clearance = station
        ? station->shield_radius + 400.0
        : profile.minimum_spawn_distance;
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
            profile.maximum_spawn_distance
        );
    }
}

// Создает случайный астероид
void Simulation::spawn_asteroid(
    std::uint32_t system_id,
    AsteroidMotion motion,
    const sim::Vec2& anchor,
    double minimum_distance,
    double maximum_distance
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
        random_generator,
        profile.minimum_radius,
        profile.maximum_radius
    );
    asteroid.density = random_range(
        random_generator,
        profile.minimum_density,
        profile.maximum_density
    );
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
        } * random_range(
            random_generator,
            profile.minimum_added_speed,
            profile.maximum_added_speed
        );
    }

    asteroid.previous_position = asteroid.body.position;
    asteroid.anchor_time = simulation_time;
    asteroid_list.push_back(asteroid);
}

// Поддерживает поле астероидов у камеры
void Simulation::maintain_asteroid_field(
    std::uint32_t system_id,
    sim::Vec2 camera_position,
    double visible_world_radius
) {
    StarSystem* system = find_star_system_mutable(system_id);

    if (!system) {
        return;
    }

    AsteroidFieldProfile& profile = system->asteroid_field;

    if (visible_world_radius > profile.maximum_visible_radius) {
        return;
    }

    if (simulation_time - system->last_asteroid_maintenance_time
        < profile.maintenance_interval) {
        return;
    }

    system->last_asteroid_maintenance_time = simulation_time;

    // Удаляем только дальние и незащищенные цели
    asteroid_list.erase(
        std::remove_if(
            asteroid_list.begin(),
            asteroid_list.end(),
            [&](const Asteroid& asteroid) {
                return asteroid.current_system_id == system_id
                    && !asteroid_is_protected(asteroid.id)
                    && (asteroid.body.position - camera_position).length()
                        > profile.cleanup_distance;
            }
        ),
        asteroid_list.end()
    );

    // Считаем астероиды рядом с камерой
    std::size_t local_count = 0;

    for (const Asteroid& asteroid : asteroid_list) {
        if (asteroid.current_system_id == system_id
            && (asteroid.body.position - camera_position).length()
                <= profile.maximum_spawn_distance) {
            local_count++;
        }
    }

    const std::size_t system_count = static_cast<std::size_t>(std::count_if(
        asteroid_list.begin(),
        asteroid_list.end(),
        [&](const Asteroid& asteroid) {
            return asteroid.current_system_id == system_id;
        }
    ));

    // Ограничиваем пополнение плотностью, общим лимитом и четырьмя объектами
    const std::size_t required = local_count < profile.target_population
        ? profile.target_population - local_count
        : 0;
    const std::size_t available = system_count < profile.maximum_population
        ? profile.maximum_population - system_count
        : 0;
    const std::size_t count = std::min({
        profile.maximum_spawn_per_update,
        required,
        available
    });
    const double minimum = clamp(
        visible_world_radius + 250.0,
        profile.minimum_spawn_distance,
        profile.maximum_spawn_distance
    );

    // Чередуем тип движения новых астероидов
    for (std::size_t index = 0; index < count; index++) {
        const double selector = random_range(random_generator, 0.0, 1.0);
        AsteroidMotion motion = AsteroidMotion::Gravitating;

        if (selector < profile.static_share) {
            motion = AsteroidMotion::Static;
        } else if (selector < profile.static_share + profile.inertial_share) {
            motion = AsteroidMotion::Inertial;
        }

        spawn_asteroid(
            system_id,
            motion,
            camera_position,
            minimum,
            std::min(profile.maximum_spawn_distance, minimum + 4'000.0)
        );
    }
}

} // namespace sim
