#include "sim/Simulation.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace sim {

// Создает симуляцию и начальную сцену
Simulation::Simulation(std::uint32_t seed) {
    reset(seed);
}

// Сбрасывает состояние симуляции
void Simulation::reset(std::uint32_t seed) {
    civilian_acceleration.clear();
    // Сбрасываем счетчики и генератор случайных чисел
    seed_value = seed;
    random_generator.seed(seed_value);
    next_entity_id = 1;
    active_spacecraft_id = 0;
    simulation_time = 0.0;
    warp_request_sequence = 0;
    warp_transit_sequence = 0;
    warp_tick_fraction = 0;
    last_time_step = constants::fixed_time_step;
    score_value = 0;

    // Удаляем объекты предыдущей сцены
    spacecraft_list.clear();
    station_list.clear();
    missile_list.clear();
    projectile_list.clear();
    asteroid_list.clear();
    gravity_sources.clear();
    event_queue.clear();
    ship_telemetry = {};
    universe_state = {};
    faction_diplomacy = {};
    passage_permits = {};
    ship_factions.clear();
    system_controllers.clear();
    gate_policies.clear();
    edge_policies.clear();
    station_policies.clear();
    solar_system_id = 0;
    active_star_system_id = 0;
    saturn_body_id = 0;
    pan_body_id = 0;

    // Создаем новую сцену в правильном порядке
    initialize_universe();
    initialize_gravity_sources();
    initialize_stations();
    initialize_spacecrafts();
    generate_asteroids();
    validate_world();
}
// Выполняет один шаг симуляции
bool Simulation::queue_civilian_acceleration(std::uint32_t ship_id, Vec2 acceleration, double reserve) {
    const auto* ship = find_spacecraft(ship_id);
    if (!ship || !ship->alive() || ship->docked() || ship->warp_drive.active() ||
        !std::isfinite(acceleration.x) || !std::isfinite(acceleration.y) ||
        !std::isfinite(reserve) || reserve < 0 || ship->fuel_mass <= reserve) return false;
    civilian_acceleration.insert_or_assign(ship_id, std::pair{acceleration, reserve});
    return true;
}

void Simulation::step(double time_step, const ControlState& controls) {
    if (time_step <= 0.0) {
        return;
    }

    last_time_step = time_step;

    // Сначала перемещаем все физические объекты
    update_universe();
    update_warp_drives(time_step);
    update_spacecrafts(time_step, controls);
    civilian_acceleration.clear();
    update_stations(time_step);
    resolve_docking_assists();
    update_missiles(time_step);
    update_projectiles(time_step);
    update_asteroids(time_step);

    // Переводим небесные тела в новый момент времени
    simulation_time += time_step;
    update_universe();
    update_gravity_sources();

    // Затем обрабатываем контакты и удаляем разрушенные объекты
    resolve_collisions();
    resolve_station_collisions();
    resolve_celestial_collisions();
    remove_dead_entities();
    update_docked_ships();
}

// Удаляет неактивные объекты
void Simulation::remove_dead_entities() {
    // Удаляем завершившие полет ракеты
    missile_list.erase(
        std::remove_if(
            missile_list.begin(),
            missile_list.end(),
            [](const Missile& missile) { return !missile.alive; }
        ),
        missile_list.end()
    );
    // Удаляем использованные снаряды
    projectile_list.erase(
        std::remove_if(
            projectile_list.begin(),
            projectile_list.end(),
            [](const Projectile& projectile) { return !projectile.alive; }
        ),
        projectile_list.end()
    );
    // Удаляем уничтоженные астероиды
    asteroid_list.erase(
        std::remove_if(
            asteroid_list.begin(),
            asteroid_list.end(),
            [](const Asteroid& asteroid) { return !asteroid.alive; }
        ),
        asteroid_list.end()
    );

    // Снимаем захват удаленных целей
    for (Spacecraft& ship : spacecraft_list) {
        const Asteroid* target = ship.selected_target
            ? find_asteroid(*ship.selected_target)
            : nullptr;

        if (ship.selected_target
            && (!target
                || !target->alive
                || target->current_system_id != ship.current_system_id)) {
            ship.selected_target.reset();
        }
    }
}
// Ищет астероид рядом с точкой
TargetSelectionResult Simulation::select_target(
    const sim::Vec2& world_position,
    double radius
) {
    const Asteroid* best = nullptr;
    double best_distance = radius;

    // Ищем ближайший астероид под курсором
    for (const Asteroid& asteroid : asteroid_list) {
        if (asteroid.current_system_id != active_spacecraft().current_system_id) {
            continue;
        }

        const double distance = (asteroid.body.position - world_position).length();

        if (distance <= best_distance) {
            best = &asteroid;
            best_distance = distance;
        }
    }

    if (!best) {
        clear_target();
        return {TargetSelectionStatus::Empty, {}, 0.0};
    }

    return select_target(best->id);
}

// Проверяет цель перед захватом
TargetSelectionResult Simulation::select_target(std::uint32_t target_id) {
    // Проверяем существование выбранного астероида
    const Asteroid* asteroid = find_asteroid(target_id);

    if (!asteroid
        || asteroid->current_system_id != active_spacecraft().current_system_id) {
        return {TargetSelectionStatus::Empty, {}, 0.0};
    }

    // Проверяем дальность радара активного корабля
    const double distance = (
        asteroid->body.position - active_spacecraft().body.position
    ).length();

    if (distance > active_spacecraft().target_acquisition_range) {
        return {TargetSelectionStatus::OutOfRange, asteroid->id, distance};
    }

    active_spacecraft().selected_target = asteroid->id;
    return {TargetSelectionStatus::Acquired, asteroid->id, distance};
}

// Снимает захват цели
void Simulation::clear_target() {
    active_spacecraft().selected_target.reset();
}

// Выбирает оружие корабля
void Simulation::set_selected_weapon(WeaponType type) {
    if (active_spacecraft().supports_weapon(type)) {
        active_spacecraft().selected_weapon = type;
    }
}

// Переключает активный корабль
void Simulation::cycle_active_spacecraft() {
    if (spacecraft_list.empty()) {
        return;
    }

    // Находим текущий корабль в списке
    const auto iterator = std::find_if(
        spacecraft_list.begin(),
        spacecraft_list.end(),
        [&](const Spacecraft& ship) {
            return ship.id == active_spacecraft_id;
        }
    );
    // После последнего корабля возвращаемся к первому
    const auto next = iterator == spacecraft_list.end()
        || std::next(iterator) == spacecraft_list.end()
        ? spacecraft_list.begin()
        : std::next(iterator);

    active_spacecraft_id = next->id;
    active_star_system_id = next->current_system_id;
}

// Возвращает активный корабль для чтения
const Spacecraft& Simulation::active_spacecraft() const {
    const Spacecraft* found = find_spacecraft(active_spacecraft_id);

    if (!found) {
        throw std::logic_error("Активный корабль не найден");
    }

    return *found;
}

// Возвращает активный корабль для изменения
Spacecraft& Simulation::active_spacecraft() {
    Spacecraft* found = find_spacecraft(active_spacecraft_id);

    if (!found) {
        throw std::logic_error("Активный корабль не найден");
    }

    return *found;
}

// Ищет корабль по ID для чтения
const Spacecraft* Simulation::find_spacecraft(std::uint32_t id) const {
    const auto iterator = std::find_if(
        spacecraft_list.begin(),
        spacecraft_list.end(),
        [id](const Spacecraft& ship) {
            return ship.id == id;
        }
    );

    return iterator == spacecraft_list.end() ? nullptr : &*iterator;
}

// Ищет корабль по ID для изменения
Spacecraft* Simulation::find_spacecraft(std::uint32_t id) {
    const auto iterator = std::find_if(
        spacecraft_list.begin(),
        spacecraft_list.end(),
        [id](const Spacecraft& ship) {
            return ship.id == id;
        }
    );

    return iterator == spacecraft_list.end() ? nullptr : &*iterator;
}

const OrbitalStation& Simulation::solar_station() const {
    const auto iterator = std::find_if(
        station_list.begin(),
        station_list.end(),
        [&](const OrbitalStation& station) {
            return station.current_system_id == solar_system_id;
        }
    );

    if (iterator == station_list.end()) {
        throw std::logic_error("Solar station is not initialized");
    }

    return *iterator;
}

OrbitalStation& Simulation::solar_station() {
    return const_cast<OrbitalStation&>(
        static_cast<const Simulation&>(*this).solar_station()
    );
}

const OrbitalStation* Simulation::find_station(std::uint32_t id) const {
    const auto iterator = std::find_if(
        station_list.begin(),
        station_list.end(),
        [id](const OrbitalStation& station) {
            return station.id == id;
        }
    );

    return iterator == station_list.end() ? nullptr : &*iterator;
}

OrbitalStation* Simulation::find_station(std::uint32_t id) {
    return const_cast<OrbitalStation*>(
        static_cast<const Simulation&>(*this).find_station(id)
    );
}

const OrbitalStation* Simulation::find_nearest_station(
    std::uint32_t system_id,
    const Vec2& position
) const {
    const OrbitalStation* nearest = nullptr;
    double nearest_distance = std::numeric_limits<double>::max();

    for (const OrbitalStation& station : station_list) {
        if (station.current_system_id != system_id) {
            continue;
        }

        const double distance = (station.structural_origin() - position).length();

        if (distance < nearest_distance) {
            nearest = &station;
            nearest_distance = distance;
        }
    }

    return nearest;
}

// Ищет ракету по ID
const Missile* Simulation::find_missile(std::uint32_t id) const {
    const auto iterator = std::find_if(
        missile_list.begin(),
        missile_list.end(),
        [id](const Missile& missile) {
            return missile.id == id;
        }
    );

    return iterator == missile_list.end() ? nullptr : &*iterator;
}

// Ищет астероид по ID
const Asteroid* Simulation::find_asteroid(std::uint32_t id) const {
    const auto iterator = std::find_if(
        asteroid_list.begin(),
        asteroid_list.end(),
        [id](const Asteroid& asteroid) {
            return asteroid.id == id;
        }
    );

    return iterator == asteroid_list.end() ? nullptr : &*iterator;
}

// Проверяет существование астероида
bool Simulation::target_exists(std::uint32_t id) const {
    return find_asteroid(id) != nullptr;
}

// Проверяет защиту астероида от удаления
bool Simulation::asteroid_is_protected(std::uint32_t id) const {
    // Не удаляем цели кораблей
    for (const Spacecraft& ship : spacecraft_list) {
        if (ship.selected_target == id) {
            return true;
        }
    }

    // Не удаляем цели активных ракет
    return std::any_of(
        missile_list.begin(),
        missile_list.end(),
        [id](const Missile& missile) {
            return missile.alive && missile.target == id;
        }
    );
}

// Возвращает расстояние до цели
double Simulation::selected_target_distance() const {
    const Asteroid* target = active_spacecraft().selected_target
        ? find_asteroid(*active_spacecraft().selected_target)
        : nullptr;

    return target
        ? (target->body.position - active_spacecraft().body.position).length()
        : 0.0;
}

// Проверяет дальность захвата цели
bool Simulation::selected_target_in_range() const {
    return active_spacecraft().selected_target
        && selected_target_distance() <= active_spacecraft().target_acquisition_range;
}

// Переключает гравитацию Пана
void Simulation::toggle_pan_gravity() {
    // Защита от обращения за границы массива, если источники еще не созданы
    if (gravity_sources.size() < 2) {
        return;
    }

    gravity_sources[1].enabled = !gravity_sources[1].enabled;
}

// Переключает коррекцию орбиты
bool Simulation::toggle_stationkeeping(std::uint32_t station_id) {
    OrbitalStation* station = find_station(station_id);

    if (!station) {
        return false;
    }

    station->stationkeeping_enabled = !station->stationkeeping_enabled;
    return station->stationkeeping_enabled;
}

bool Simulation::stationkeeping_enabled(std::uint32_t station_id) const {
    const OrbitalStation* station = find_station(station_id);
    return station && station->stationkeeping_enabled;
}
// Добавляет графическое событие
// Проверяет ссылки и системную принадлежность начального мира
void Simulation::validate_world() const {
    std::unordered_set<std::uint32_t> ids;
    const auto require_unique_id = [&](std::uint32_t id, const char* object_name) {
        if (id == 0 || !ids.insert(id).second) {
            throw std::logic_error(std::string("Некорректный ID объекта: ") + object_name);
        }
    };

    for (const Galaxy& galaxy : universe_state.galaxies) {
        require_unique_id(galaxy.id, "galaxy");

        for (const StarSystem& system : galaxy.star_systems) {
            require_unique_id(system.id, "star system");

            for (const CelestialBody& body : system.celestial_bodies) {
                require_unique_id(body.id, "celestial body");

                if (body.parent_body_id
                    && !find_celestial_body(system, *body.parent_body_id)) {
                    throw std::logic_error("Небесное тело ссылается на чужого родителя");
                }
            }

            for (const NavigationBeacon& beacon : system.navigation_beacons) {
                require_unique_id(beacon.id, "navigation beacon");

                if (!find_celestial_body(system, beacon.parent_body_id)) {
                    throw std::logic_error("Маяк ссылается на тело другой системы");
                }
            }
        }
    }

    for (const RouteNode& node : route_graph().nodes()) {
        require_unique_id(node.id, "route node");

        if (!find_beacon(node.beacon_id)) {
            throw std::logic_error("Узел графа ссылается на отсутствующий маяк");
        }
    }

    for (const RouteEdge& edge : route_graph().edges()) {
        if (!route_graph().find_node(edge.from_node_id)
            || !route_graph().find_node(edge.to_node_id)) {
            throw std::logic_error("Ребро графа ссылается на отсутствующий узел");
        }
    }

    for (const OrbitalStation& station : station_list) {
        require_unique_id(station.id, "orbital station");

        const StarSystem* system = find_star_system(station.current_system_id);

        if (!system || !find_celestial_body(*system, station.orbit_parent_body_id)) {
            throw std::logic_error("Station has an invalid system or orbit parent");
        }
    }

    for (const Spacecraft& ship : spacecraft_list) {
        require_unique_id(ship.id, "spacecraft");

        if (!find_star_system(ship.current_system_id)) {
            throw std::logic_error("Корабль находится в отсутствующей системе");
        }
    }

    for (const Asteroid& asteroid : asteroid_list) {
        require_unique_id(asteroid.id, "asteroid");

        const StarSystem* system = find_star_system(asteroid.current_system_id);

        if (!system) {
            throw std::logic_error("Астероид находится в отсутствующей системе");
        }

        if (asteroid.motion == AsteroidMotion::Static
            && !find_celestial_body(*system, asteroid.orbit_parent_body_id)) {
            throw std::logic_error("Статический астероид не имеет тела орбиты");
        }
    }

    if (!find_star_system(active_star_system_id)
        || !find_spacecraft(active_spacecraft_id)) {
        throw std::logic_error("Активная система или корабль не существуют");
    }
}

void Simulation::push_event(
    SimulationEventType type,
    std::uint32_t system_id,
    const sim::Vec2& position,
    const sim::Vec2& velocity,
    std::uint32_t entity_id
) {
    // Ограничиваем очередь, чтобы она не росла бесконечно
    if (event_queue.size() >= 1'024) {
        event_queue.erase(event_queue.begin());
    }

    event_queue.push_back({type, system_id, position, velocity, entity_id});
}

// Возвращает накопленные события
std::vector<SimulationEvent> Simulation::consume_events() {
    std::vector<SimulationEvent> result;
    result.swap(event_queue);
    return result;
}

// Возвращает новый ID объекта
std::uint32_t Simulation::next_id() {
    return next_entity_id++;
}

} // namespace sim
