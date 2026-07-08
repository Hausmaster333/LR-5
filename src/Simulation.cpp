#include "sim/Simulation.hpp"

#include <algorithm>
#include <utility>

namespace sim {

// Создает симуляцию и начальную сцену
Simulation::Simulation(std::uint32_t seed) {
    reset(seed);
}

// Сбрасывает состояние симуляции
void Simulation::reset(std::uint32_t seed) {
    // Сбрасываем счетчики и генератор случайных чисел
    seed_value = seed;
    random_generator.seed(seed_value);
    next_entity_id = 1;
    active_spacecraft_id = 0;
    simulation_time = 0.0;
    score_value = 0;
    last_asteroid_maintenance_time = -1'000.0;

    // Удаляем объекты предыдущей сцены
    spacecraft_list.clear();
    missile_list.clear();
    projectile_list.clear();
    asteroid_list.clear();
    gravity_sources.clear();
    event_queue.clear();
    ship_telemetry = {};
    station_telemetry = {};
    universe_state = {};
    current_route = {};
    has_current_route = false;
    solar_system_id = 0;
    trappist_system_id = 0;
    active_star_system_id = 0;
    sun_body_id = 0;
    saturn_body_id = 0;
    pan_body_id = 0;
    saturn_beacon_id = 0;
    solar_interstellar_beacon_id = 0;
    trappist_interstellar_beacon_id = 0;
    andromeda_system_id = 0;
    andromeda_interstellar_beacon_id = 0;

    // Создаем новую сцену в правильном порядке
    initialize_universe();
    initialize_gravity_sources();
    initialize_station();
    initialize_spacecrafts();
    generate_asteroids();
}
// Выполняет один шаг симуляции
void Simulation::step(double time_step, const ControlState& controls) {
    if (time_step <= 0.0) {
        return;
    }

    // Сначала перемещаем все физические объекты
    update_universe(time_step);
    update_warp_drives(time_step);
    update_spacecrafts(time_step, controls);
    update_station(time_step);
    resolve_docking_assists();
    update_missiles(time_step);
    update_projectiles(time_step);
    update_asteroids(time_step);

    // Переводим небесные тела в новый момент времени
    simulation_time += time_step;
    update_universe(0.0);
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
        if (ship.selected_target && !target_exists(*ship.selected_target)) {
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
        if (asteroid.current_system_id != 0
            && asteroid.current_system_id != active_spacecraft().current_system_id) {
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

    if (!asteroid) {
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
    return found ? *found : spacecraft_list.front();
}

// Возвращает активный корабль для изменения
Spacecraft& Simulation::active_spacecraft() {
    Spacecraft* found = find_spacecraft(active_spacecraft_id);
    return found ? *found : spacecraft_list.front();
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
        [&](const Asteroid& asteroid) {
            return asteroid.id == id
                && (asteroid.current_system_id == 0
                    || asteroid.current_system_id == active_star_system_id);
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
    gravity_sources[1].enabled = !gravity_sources[1].enabled;
}

// Переключает коррекцию орбиты
void Simulation::toggle_stationkeeping() {
    station_state.stationkeeping_enabled = !station_state.stationkeeping_enabled;
}
// Добавляет графическое событие
void Simulation::push_event(
    SimulationEventType type,
    const sim::Vec2& position,
    const sim::Vec2& velocity,
    std::uint32_t entity_id
) {
    // Ограничиваем очередь, чтобы она не росла бесконечно
    if (event_queue.size() >= 1'024) {
        event_queue.erase(event_queue.begin());
    }

    event_queue.push_back({type, position, velocity, entity_id});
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
