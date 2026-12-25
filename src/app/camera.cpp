#include "app/view_model.hpp"
#include "app/application.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

// Вычисляет масштаб интерфейса
float Application::ui_scale() const {
    const sf::Vector2u size = window.getSize();
    const float scale = std::min(size.x / 1280.0f, size.y / 720.0f);
    return std::max(1.0f, std::min(scale, 2.25f));
}

// Возвращает центр окна в пикселях
sf::Vector2f Application::screen_center() const {
    const sf::Vector2u size = window.getSize();
    return {size.x * 0.5f, size.y * 0.5f};
}

// Переводит мировую координату в экранную
sf::Vector2f Application::world_to_screen(const sim::Vec2& point) const {
    const auto center = screen_center();
    const auto mapped = app::MapTransform{camera.position, {center.x, center.y}, camera.zoom}.to_screen(point);
    return {static_cast<float>(mapped.x), static_cast<float>(mapped.y)};
}

// Переводит координату курсора в мировую
sim::Vec2 Application::screen_to_world(sf::Vector2i point) const {
    const auto center = screen_center();
    return app::MapTransform{camera.position, {center.x, center.y}, camera.zoom}.to_world(
        {static_cast<double>(point.x), static_cast<double>(point.y)});
}

// Возвращает видимый радиус мира
double Application::visible_world_radius() const {
    const sf::Vector2u size = window.getSize();
    return 0.5 * std::sqrt(static_cast<double>(size.x) * size.x
        + static_cast<double>(size.y) * size.y) / camera.zoom;
}

// Показывает, что масштаб уже достаточно дальний для слоя звёздной системы
bool Application::strategic_map_visible() const {
    return camera.mode == CameraMode::StrategicMap;
}

const sim::WorldSystem* Application::strategic_system() const {
    if (strategic_system_id != 0) {
        return simulation_state.find_star_system(strategic_system_id);
    }

    return &simulation_state.active_star_system();
}

const sim::WorldGalaxy* Application::strategic_galaxy() const {
    if (strategic_galaxy_id != 0) {
        for (const sim::WorldGalaxy& galaxy : simulation_state.atlas()) {
            if (galaxy.id == strategic_galaxy_id) {
                return &galaxy;
            }
        }
    }

    if (const sim::WorldSystem* system = strategic_system()) {
        return simulation_state.map_galaxy_for_system(system->id);
    }

    return nullptr;
}


std::size_t Application::active_system_missile_count() const {
    const std::uint32_t system_id = simulation_state.active_star_system_id_value();

    return static_cast<std::size_t>(std::count_if(
        simulation_state.missiles().begin(),
        simulation_state.missiles().end(),
        [system_id](const sim::MissileRead& missile) {
            return missile.current_system_id == system_id;
        }
    ));
}

const sim::MissileRead* Application::active_system_missile_at(std::size_t requested_index) const {
    const std::uint32_t system_id = simulation_state.active_star_system_id_value();
    std::size_t current_index = 0;

    for (const sim::MissileRead& missile : simulation_state.missiles()) {
        if (missile.current_system_id != system_id) {
            continue;
        }

        if (current_index == requested_index) {
            return &missile;
        }

        current_index++;
    }

    return nullptr;
}

bool Application::is_interstellar_beacon(const sim::BeaconRead& beacon) const {
    return beacon.type == sim::NavigationBeaconType::Interstellar;
}

// Возвращает камеру к кораблю
void Application::follow_ship() {
    const sim::SpacecraftRead& ship = simulation_state.active_spacecraft();
    camera.follow_ship(ship.current_system_id, ship.body.position);
}

void Application::return_to_ship() {
    if (strategic_map_visible()) {
        navigation.clear_preview();
        camera.zoom = 1.0;
    }

    follow_ship();
}

sim::Vec2 Application::system_map_center(const sim::WorldSystem& system) const {
    return app::system_map_origin(system.celestial_bodies);
}

double Application::system_map_zoom(const sim::WorldSystem& system) const {
    const sf::Vector2u size = window.getSize();
    const double view_size = static_cast<double>(std::min(size.x, size.y));
    const sim::Vec2 center = system_map_center(system);
    double maximum_distance = 1.0e9;

    for (const sim::CelestialRead& body : system.celestial_bodies) {
        maximum_distance = std::max(maximum_distance, (body.body.position - center).length());
    }

    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        maximum_distance = std::max(
            maximum_distance,
            (beacon.body.position - center).length()
        );
    }

    const sim::SpacecraftRead& ship = simulation_state.active_spacecraft();

    if (ship.current_system_id == system.id) {
        maximum_distance = std::max(
            maximum_distance,
            (ship.body.position - center).length()
        );
    }

    return view_size / (maximum_distance * 2.4);
}

sim::Vec2 Application::galaxy_map_center(const sim::WorldGalaxy& galaxy) const {
    sim::Vec2 center;

    for (const sim::WorldSystem& system : galaxy.star_systems) {
        center += system.interstellar_position_ly;
    }

    if (!galaxy.star_systems.empty()) {
        center /= static_cast<double>(galaxy.star_systems.size());
    }

    return center;
}

double Application::galaxy_map_zoom(const sim::WorldGalaxy& galaxy) const {
    const sim::Vec2 center = galaxy_map_center(galaxy);
    double maximum_distance = 12.0;

    for (const sim::WorldSystem& system : galaxy.star_systems) {
        maximum_distance = std::max(
            maximum_distance,
            (system.interstellar_position_ly - center).length()
        );
    }

    return static_cast<double>(std::min(window.getSize().x, window.getSize().y))
        / (maximum_distance * 2.7);
}

sim::Vec2 Application::universe_map_center() const {
    const auto& galaxies = simulation_state.atlas();
    sim::Vec2 center;

    for (const sim::WorldGalaxy& galaxy : galaxies) {
        center += galaxy.universe_position_ly;
    }

    if (!galaxies.empty()) {
        center /= static_cast<double>(galaxies.size());
    }

    return center;
}

double Application::universe_map_zoom() const {
    const auto& galaxies = simulation_state.atlas();
    const sim::Vec2 center = universe_map_center();
    double maximum_distance = 1.0;

    for (const sim::WorldGalaxy& galaxy : galaxies) {
        maximum_distance = std::max(
            maximum_distance,
            (galaxy.universe_position_ly - center).length()
        );
    }

    return static_cast<double>(std::min(window.getSize().x, window.getSize().y))
        / (maximum_distance * 2.4);
}

void Application::open_system_map(std::uint32_t system_id, bool fit_view) {
    const sim::WorldSystem* system = simulation_state.find_star_system(system_id);

    if (!system) {
        show_status("Звёздная система карты не найдена");
        return;
    }

    strategic_map_level = StrategicMapLevel::StarSystem;
    strategic_system_id = system->id;

    if (const sim::WorldGalaxy* galaxy = simulation_state.map_galaxy_for_system(system->id)) {
        strategic_galaxy_id = galaxy->id;
    }

    camera.show_strategic_map(
        fit_view ? system_map_center(*system) : camera.position
    );

    if (fit_view) {
        camera.zoom = system_map_zoom(*system);
    }
}

double Application::local_entry_zoom() const {
    return 0.5 * std::hypot(
        static_cast<double>(window.getSize().x),
        static_cast<double>(window.getSize().y)
    ) / 1.6e9;
}

double Application::local_exit_zoom() const {
    return 0.5 * std::hypot(
        static_cast<double>(window.getSize().x),
        static_cast<double>(window.getSize().y)
    ) / 2.2e9;
}

bool Application::tactical_beacons_visible() const {
    return visible_world_radius() <= 2.0e9;
}

void Application::enter_local_view_from_system_map() {
    if (strategic_system_id == 0) {
        return;
    }

    camera.viewed_system_id = strategic_system_id;
    camera.enter_free_mode();
    show_status("Локальная область");
}

void Application::open_strategy_map(std::optional<std::uint32_t> galaxy_id) {
    if (galaxy_id) open_galaxy_map(*galaxy_id);
    const auto* galaxy = galaxy_id ? strategic_galaxy() :
        simulation_state.map_galaxy_for_system(simulation_state.active_star_system_id_value());
    if (!galaxy) {
        open_universe_map();
        return;
    }
    if (!galaxy_id) open_galaxy_map(galaxy->id);
    const auto area = strategy_panel_bounds();
    const double height = area.top - 185 * ui_scale();
    if (height <= 0 || area.width <= 0) return;

    // Вписываем порты выбранной галактики в область над панелью приказов.
    std::optional<sim::Vec2> low;
    sim::Vec2 high{};
    for (const auto& port : game.outposts()) {
        if (simulation_state.map_galaxy_for_system(port.system) != galaxy) continue;
        const auto point = simulation_state.map_system(port.system)->interstellar_position_ly;
        if (!low) {
            high = point;
            low = point;
        }
        low->x = std::min(low->x, point.x);
        low->y = std::min(low->y, point.y);
        high.x = std::max(high.x, point.x);
        high.y = std::max(high.y, point.y);
    }
    if (!low) return;
    const double fit = std::min(area.width * 0.62 / std::max(1.0, high.x - low->x),
                                height / std::max(1.0, high.y - low->y));
    camera.zoom = std::max(camera.zoom, std::min({fit, camera.maximum_zoom, 2.8 * camera.zoom}));
    camera.position = (*low + high) * 0.5;
    camera.position.y -= (screen_center().y - area.top / 2) / camera.zoom;
}

void Application::open_galaxy_map(std::uint32_t galaxy_id, std::optional<sim::Vec2> forced_center) {
    const sim::WorldGalaxy* selected = nullptr;

    for (const sim::WorldGalaxy& galaxy : simulation_state.atlas()) {
        if (galaxy.id == galaxy_id) {
            selected = &galaxy;
            break;
        }
    }

    if (!selected) {
        show_status("Галактика карты не найдена");
        return;
    }

    strategic_map_level = StrategicMapLevel::Galaxy;
    strategic_galaxy_id = selected->id;
    camera.show_strategic_map(forced_center.value_or(galaxy_map_center(*selected)));
    camera.zoom = galaxy_map_zoom(*selected);
}

void Application::open_universe_map(std::optional<sim::Vec2> forced_center) {
    const auto& galaxies = simulation_state.atlas();

    if (galaxies.empty()) {
        return;
    }

    strategic_map_level = StrategicMapLevel::Universe;
    camera.show_strategic_map(forced_center.value_or(universe_map_center()));
    camera.zoom = universe_map_zoom();
    if (observer_mode == ObserverMode::Strategy && !forced_center) {
        const auto top = strategy_panel_bounds().top;
        camera.zoom *= std::max(0.35, (top - 125 * ui_scale()) / static_cast<double>(window.getSize().y));
        camera.position.y -= (screen_center().y - top / 2) / camera.zoom;
    }
}

// Переключает карту текущей системы
void Application::toggle_local_system_map() {
    if (strategic_map_visible() && strategic_map_level == StrategicMapLevel::StarSystem) {
        navigation.clear_preview();
        camera.zoom = 1.0;
        follow_ship();
        show_status("Карта закрыта");
        return;
    }

    open_system_map(simulation_state.active_star_system_id_value());
    show_status("Карта системы: ЛКМ по маяку строит маршруты");
}

void Application::toggle_interstellar_map() {
    if (strategic_map_visible() && strategic_map_level != StrategicMapLevel::StarSystem) {
        navigation.clear_preview();
        camera.zoom = 1.0;
        follow_ship();
        show_status("Стратегическая карта закрыта");
        return;
    }

    open_universe_map();
    show_status("Карта вселенной: колесо приближает к галактикам и системам");
}

void Application::sync_strategic_map_to_active_ship(StrategicMapLevel preferred_level) {
    const std::uint32_t active_system_id = simulation_state.active_star_system_id_value();
    const sim::WorldSystem* system = simulation_state.find_star_system(active_system_id);

    if (!system) {
        return;
    }

    strategic_system_id = active_system_id;

    const sim::WorldGalaxy* galaxy = simulation_state.map_galaxy_for_system(active_system_id);

    if (galaxy) {
        strategic_galaxy_id = galaxy->id;
    }

    if (preferred_level == StrategicMapLevel::StarSystem) {
        open_system_map(active_system_id);
        return;
    }

    if (preferred_level == StrategicMapLevel::Galaxy && galaxy) {
        open_galaxy_map(galaxy->id, system->interstellar_position_ly);
        return;
    }

    if (preferred_level == StrategicMapLevel::Universe) {
        strategic_map_level = StrategicMapLevel::Universe;
    }
}

void Application::sync_strategic_map_after_active_system_change() {
    const std::uint32_t active_system_id = simulation_state.active_star_system_id_value();

    if (observed_active_system_id == active_system_id) {
        return;
    }

    observed_active_system_id = active_system_id;

    if (strategic_map_visible()) {
        sync_strategic_map_to_active_ship(strategic_map_level);
    }
}

void Application::update_strategic_map_lod(sf::Vector2i focus_screen_point) {
    if (!strategic_map_visible()) {
        const sim::WorldSystem* viewed_system = simulation_state.find_star_system(
            camera.viewed_system_id
        );

        if (!viewed_system) {
            return;
        }

        const double fit_zoom = system_map_zoom(*viewed_system);

        if (camera.zoom <= local_exit_zoom() || camera.zoom <= fit_zoom * 6.0) {
            open_system_map(viewed_system->id, false);
        }

        return;
    }

    if (strategic_map_level == StrategicMapLevel::StarSystem) {
        const sim::WorldSystem* system = strategic_system();

        if (!system) {
            return;
        }

        const sim::SpacecraftRead& active_ship = simulation_state.active_spacecraft();
        const sf::Vector2f ship_screen = world_to_screen(active_ship.body.position);
        const float focus_distance = std::hypot(
            ship_screen.x - static_cast<float>(focus_screen_point.x),
            ship_screen.y - static_cast<float>(focus_screen_point.y)
        );

        if (system->id == active_ship.current_system_id
            && camera.zoom >= local_entry_zoom()
            && focus_distance <= 180.0f * ui_scale()) {
            enter_local_view_from_system_map();
            return;
        }

        if (camera.zoom < system_map_zoom(*system) * 0.75) {
            open_galaxy_map(strategic_galaxy_id, system->interstellar_position_ly);
        }

        return;
    }

    if (strategic_map_level == StrategicMapLevel::Galaxy) {
        const sim::WorldGalaxy* galaxy = strategic_galaxy();

        if (!galaxy) {
            return;
        }

        const double fit_zoom = galaxy_map_zoom(*galaxy);

        if (camera.zoom < fit_zoom * 0.65 && simulation_state.atlas().size() > 1) {
            open_universe_map(galaxy->universe_position_ly);
            return;
        }

        const double entry_zoom = std::min(fit_zoom * 4.5, camera.maximum_zoom * 0.75);

        if (camera.zoom <= entry_zoom) {
            return;
        }

        if (galaxy->star_systems.size() == 1) {
            open_system_map(galaxy->star_systems.front().id);
            return;
        }

        const sim::Vec2 focus_position = screen_to_interstellar(focus_screen_point);
        const sim::WorldSystem* best_system = nullptr;
        const double pixels = 54.0 * ui_scale();
        double best_distance = pixels / camera.zoom;

        for (const sim::WorldSystem& system : galaxy->star_systems) {
            const double distance = (system.interstellar_position_ly - focus_position).length();

            if (app::better_map_focus(distance, best_distance, system.id, best_system ? best_system->id : 0)) {
                best_system = &system;
                best_distance = distance;
            }
        }

        if (best_system) {
            open_system_map(best_system->id);
        }

        return;
    }

    if (strategic_map_level != StrategicMapLevel::Universe) {
        return;
    }

    if (camera.zoom <= universe_map_zoom() * 1.7) {
        return;
    }

    const sim::WorldGalaxy* best_galaxy = nullptr;
    float best_distance = 130.0f * ui_scale();

    for (const sim::WorldGalaxy& galaxy : simulation_state.atlas()) {
        const sf::Vector2f point = interstellar_to_screen(galaxy.universe_position_ly);
        const float distance = std::hypot(
            point.x - static_cast<float>(focus_screen_point.x),
            point.y - static_cast<float>(focus_screen_point.y)
        );

        if (app::better_map_focus(distance, best_distance, galaxy.id, best_galaxy ? best_galaxy->id : 0)) {
            best_galaxy = &galaxy;
            best_distance = distance;
        }
    }

    if (best_galaxy) {
        open_galaxy_map(best_galaxy->id);
    }
}

void Application::update_strategic_map_lod() {
    const sf::Vector2i center{
        static_cast<int>(window.getSize().x / 2),
        static_cast<int>(window.getSize().y / 2)
    };

    update_strategic_map_lod(center);
}

void Application::apply_zoom_at_screen_point(double factor, sf::Vector2i screen_point) {
    const auto center = screen_center();
    const auto view = app::MapTransform{camera.position, {center.x, center.y}, camera.zoom}.zoom_about(
        {static_cast<double>(screen_point.x), static_cast<double>(screen_point.y)}, factor, camera.minimum_zoom, camera.maximum_zoom);
    camera.zoom = view.zoom;
    camera.position = view.centre;

    if (observer_mode == ObserverMode::Sandbox) return;
    const auto old_level = strategic_map_level;
    const bool old_map = strategic_map_visible();
    update_strategic_map_lod(screen_point);
    if (old_level != strategic_map_level || old_map != strategic_map_visible()) {
        if (chart_ready) chart_fade_until = visual_time + 0.22;
    }
}

// Обновляет положение камеры
void Application::update_camera(double dt) {
    if (camera.zoom_remaining != 0) {
        apply_zoom_at_screen_point(camera.consume_zoom(dt), zoom_anchor);
    }
    if (observer_mode == ObserverMode::Sandbox) {
        update_observer_camera();
        return;
    }
    if (camera.mode == CameraMode::FollowShip) {
        camera.viewed_system_id = simulation_state.active_spacecraft()
            .current_system_id;
    }

    std::optional<sim::Vec2> station_position;

    if (camera.mode == CameraMode::FollowStation && camera.followed_station) {
        const sim::OrbitalStationRead* station = simulation_state.find_station(
            *camera.followed_station
        );

        if (station && station->current_system_id == camera.viewed_system_id) {
            station_position = station->structural_origin();
        } else {
            camera.enter_free_mode();
        }
    }

    // Ищем положение ракеты, если камера следит за ней
    std::optional<sim::Vec2> missile_position;
    if (camera.mode == CameraMode::FollowMissile && camera.followed_missile) {
        if (const auto* missile = simulation_state.find_missile(*camera.followed_missile)) {
            if (missile->current_system_id == camera.viewed_system_id) {
                missile_position = missile->body.position;
            }
        }
    }

    // Обновляем объект слежения и замечаем исчезновение ракеты
    if (camera.update_tracked_position(simulation_state.active_spacecraft().body.position,
            missile_position, station_position)) {
        show_status("Отслеживаемая ракета завершила полёт");
    }
    if (camera.mode != CameraMode::Free) return;

    // Стрелки перемещают свободную камеру
    sim::Vec2 direction;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Left)) direction.x -= 1.0;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Right)) direction.x += 1.0;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Up)) direction.y += 1.0;
    if (sf::Keyboard::isKeyPressed(sf::Keyboard::Down)) direction.y -= 1.0;
    if (direction.length_squared() > 0.0) {
        camera.position += direction.normalized() * (700.0 / camera.zoom) * dt;
    }
}
