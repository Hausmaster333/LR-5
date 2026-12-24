#include "sim/agents/agent_simulation.hpp"
#include "scenarios/lr5_roles.hpp"
#include "scenarios/lr5.hpp"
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

// Считывает управление двигателями
sim::ControlState Application::read_controls() const {
    if (observer_mode != ObserverMode::Off || strategic_map_visible()) return {};
    sim::ControlState result;
    if (!simulation_state.active_spacecraft().alive()
        || simulation_state.active_spacecraft().docked()) return result;
    result.central_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::W);
    result.left_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::Q);
    result.right_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::E);
    result.retro_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::S);
    result.gimbal_left = sf::Keyboard::isKeyPressed(sf::Keyboard::A);
    result.gimbal_right = sf::Keyboard::isKeyPressed(sf::Keyboard::D);
    return result;
}

// Обрабатывает события SFML
void Application::process_events() {
    sf::Event event{};

    // Интерфейс обрабатывает клик раньше игрового мира
    while (window.pollEvent(event)) {
        if (event.type == sf::Event::Closed) window.close();
        if (event.type == sf::Event::Resized) {
            window.setView(sf::View(sf::FloatRect(0.0f, 0.0f,
                static_cast<float>(event.size.width), static_cast<float>(event.size.height))));
        }
        if (event.type == sf::Event::KeyPressed) handle_key(event.key.code);
        if (event.type == sf::Event::MouseWheelScrolled) {
            const bool fast_zoom = sf::Keyboard::isKeyPressed(sf::Keyboard::LControl)
                || sf::Keyboard::isKeyPressed(sf::Keyboard::RControl);
            const double zoom_base = fast_zoom ? 10.0 : 1.7;

            if (event.mouseWheelScroll.wheel != sf::Mouse::VerticalWheel) continue;
            zoom_anchor = {event.mouseWheelScroll.x, event.mouseWheelScroll.y};
            const double impulse = std::log(zoom_base) * event.mouseWheelScroll.delta;
            if (impulse * zoom_remaining < 0) zoom_remaining = 0;
            zoom_remaining = std::clamp(zoom_remaining + impulse, -8.0, 8.0);
        }
        if (event.type == sf::Event::TextEntered && handle_navigation_text(event.text.unicode)) continue;
        if (event.type == sf::Event::MouseButtonPressed && event.mouseButton.button == sf::Mouse::Left) {
            const auto click = event.mouseButton;
            const auto tabs = session_tabs();
            if (tabs.contains(static_cast<float>(click.x), static_cast<float>(click.y))) {
                const auto tab = static_cast<int>(3 * (click.x - tabs.left) / tabs.width);
                const auto mode = tab == 0 ? ObserverMode::Off : tab == 1 ? ObserverMode::Sandbox : ObserverMode::Strategy;
                if (mode != observer_mode) handle_key(tab == 0 ? sf::Keyboard::Home :
                    tab == 1 ? sf::Keyboard::F6 : sf::Keyboard::F7);
                continue;
            }
        }
        if (event.type == sf::Event::MouseButtonPressed && observer_mode != ObserverMode::Off &&
            event.mouseButton.button == sf::Mouse::Left) {
            handle_observer_click({event.mouseButton.x, event.mouseButton.y});
            continue;
        }
        if (event.type == sf::Event::MouseButtonPressed
            && event.mouseButton.button == sf::Mouse::Left) {
            // Панель и РЛС имеют приоритет над выбором в мире
            const sf::Vector2i point(event.mouseButton.x, event.mouseButton.y);
            if (handle_navigation_click(point) || handle_route_preview_panel_click(point)) {
                continue;
            }

            if (strategic_map_visible()) {
                handle_strategic_map_click(point);
            } else if (!(diagnostics_visible || help_visible)
                || (!handle_missile_panel_click(point) && !handle_radar_click(point))) {
                // Координаты клика относятся к наблюдаемой системе: в свободной камере
                // по чужой системе цель не выбираем (по образцу фильтрации в handle_radar_click)
                if (camera.viewed_system_id != simulation_state.active_star_system_id_value()) {
                    show_status("Выбор цели возможен только в активной системе");
                } else {
                    const auto result = simulation_state.select_target(
                        screen_to_world(point),
                        std::max(5.0, 18.0 / zoom)
                    );
                    if (result.status == sim::TargetSelectionStatus::OutOfRange) {
                        show_status("Цель вне дальности: " + fixed(result.distance / 1000.0, 2) + " км");
                    }
                }
            }
        }
        if (event.type == sf::Event::MouseButtonPressed
            && event.mouseButton.button == sf::Mouse::Right) {
            // Правая кнопка переводит камеру в свободный режим
            if (observer_mode == ObserverMode::Sandbox) observed_ship.reset();
            dragging_camera = true;
            last_mouse_position = {event.mouseButton.x, event.mouseButton.y};
            if (!strategic_map_visible()) {
                camera.enter_free_mode();
            }
        }
        if (event.type == sf::Event::MouseButtonReleased
            && event.mouseButton.button == sf::Mouse::Right) dragging_camera = false;
        if (event.type == sf::Event::MouseMoved && dragging_camera) {
            const sf::Vector2i current(event.mouseMove.x, event.mouseMove.y);
            const sf::Vector2i delta = current - last_mouse_position;
            camera.position.x -= delta.x / zoom;
            camera.position.y += delta.y / zoom;
            last_mouse_position = current;
        }
    }
}

bool Application::route_preview_active() const {
    return !pending_routes.empty();
}

bool Application::handle_route_preview_panel_click(sf::Vector2i mouse) {
    if (!route_preview_active()) {
        return false;
    }

    const sf::FloatRect bounds = route_preview_panel_bounds();
    const sf::Vector2f point(
        static_cast<float>(mouse.x),
        static_cast<float>(mouse.y)
    );

    if (!bounds.contains(point)) {
        return false;
    }

    if (route_preview_confirm_bounds().contains(point)) {
        confirm_pending_route();
        return true;
    }
    for (std::size_t index = 0; index < pending_routes.size(); ++index) {
        if (route_preview_option_bounds(index).contains(point)) {
            select_pending_route(index);
            break;
        }
    }

    return true;
}

void Application::clear_route_preview() {
    pending_routes.clear();
    selected_pending_route = 0;
    pending_target_beacon.reset();
}

void Application::select_pending_route(std::size_t index) {
    if (pending_routes.empty()) {
        return;
    }

    selected_pending_route = std::min(index, pending_routes.size() - 1);
    show_status("Маршрут " + std::to_string(selected_pending_route + 1)
        + " выбран, Enter — запуск");
}

void Application::confirm_pending_route() {
    if (pending_routes.empty() || selected_pending_route >= pending_routes.size()) {
        return;
    }

    const auto ship = simulation_state.active_spacecraft_id_value();
    const auto agent = game.agents() ? game.agents()->inspect(ship) : std::nullopt;
    const auto& route = pending_routes[selected_pending_route];
    for (std::size_t index = 0; index < route.legs.size(); ++index) {
        if (route.implicit_at(index)) continue;
        const auto* edge = simulation_state.route_graph().find_edge(route.legs[index].edge);
        if (edge && simulation_state.passage_open(*edge) && simulation_state.edge_access_for_ship(ship, *edge)) continue;
        navigation_previous_route = route;
        navigation_refusal = !edge ? "Связь маршрута недоступна" :
            !simulation_state.passage_open(*edge) ? "Переход закрыт" : "Нет допуска для этого корабля";
        navigation_focus_beacon = pending_target_beacon;
        clear_route_preview();
        show_status(navigation_refusal);
        return;
    }
    const auto result = agent ? game.agents()->manual_travel(ship, agent->permit, route)
        : simulation_state.start_warp_route(route);

    if (!result.success) {
        navigation_previous_route = route;
        navigation_refusal = result.error;
        show_status(result.error);
        return;
    }

    navigation_previous_route.reset();
    navigation_refusal.clear();
    clear_route_preview();
    show_status(agent ? "Запуск маршрута поставлен в очередь" : "Варп-прыжок подтверждён");
}

bool Application::handle_route_preview_key(sf::Keyboard::Key key) {
    if (!route_preview_active()) {
        return false;
    }

    if (key == sf::Keyboard::Escape) {
        clear_route_preview();
        show_status("Маршрут отменён");
        return true;
    }

    if (key == sf::Keyboard::Enter) {
        confirm_pending_route();
        return true;
    }

    if (key == sf::Keyboard::Num1) {
        select_pending_route(0);
        return true;
    }

    if (key == sf::Keyboard::Num2) {
        select_pending_route(1);
        return true;
    }

    if (key == sf::Keyboard::Num3) {
        select_pending_route(2);
        return true;
    }

    if ((key == sf::Keyboard::Left || key == sf::Keyboard::Up) && selected_pending_route > 0) {
        select_pending_route(selected_pending_route - 1);
        return true;
    }

    if ((key == sf::Keyboard::Right || key == sf::Keyboard::Down) && selected_pending_route + 1 < pending_routes.size()) {
        select_pending_route(selected_pending_route + 1);
        return true;
    }

    return false;
}

// Обрабатывает одноразовое нажатие клавиши
void Application::handle_key(sf::Keyboard::Key key) {
    if (key == sf::Keyboard::F6 || key == sf::Keyboard::F7 || key == sf::Keyboard::Home ||
        key == sf::Keyboard::Escape || key == sf::Keyboard::B || key == sf::Keyboard::V) {
        chart_fade_until = 0;
        chart_ready = false;
        zoom_remaining = 0;
    }
    if (game.frontier() && (key == sf::Keyboard::P || key == sf::Keyboard::Pause) && !navigation_search_open) {
        paused = !paused;
        return;
    }
    if (game.frontier() && observer_mode == ObserverMode::Off && !navigation_search_open && key == sf::Keyboard::Tab) {
        handle_observer_key(sf::Keyboard::F6);
        return;
    }
    const bool speed_key = key == sf::Keyboard::Comma || key == sf::Keyboard::Period ||
        key == sf::Keyboard::Subtract || key == sf::Keyboard::Add;
    if (!(game.frontier() && speed_key && !navigation_search_open) && (handle_observer_key(key) || handle_navigation_key(key))) return;
    if (game.agents() && key == sf::Keyboard::F8) {
        const auto ship = simulation_state.active_spacecraft_id_value();
        if (const auto agent = game.agents()->inspect(ship)) {
            const auto next = agent->permit.owner == agents::Controller::Player
                ? agents::Controller::Agent : agents::Controller::Player;
            if (game.agents()->request_control(ship, next)) {
                clear_route_preview();
                show_status("Передача управления на следующем тике");
            }
        }
        return;
    }
    if (game.agents() && (key == sf::Keyboard::R || key == sf::Keyboard::N)) {
        show_status("Перезапустите гражданскую сессию для нового мира");
        return;
    }
    if (game.agents() && key == sf::Keyboard::F) {
        const auto ship = simulation_state.active_spacecraft_id_value();
        if (const auto agent = game.agents()->inspect(ship)) {
            const auto queued = game.agents()->manual_docking(ship, agent->permit);
            show_status(queued ? "Команда стыковки поставлена в очередь" :
                "Управление кораблём у агента: F8 для передачи");
            return;
        }
    }
    if (!game.frontier() && game.agents() && (key == sf::Keyboard::Space || key == sf::Keyboard::Num1 ||
        key == sf::Keyboard::Num2 || key == sf::Keyboard::Num3) && !route_preview_active()) return;
    if (handle_route_preview_key(key)) {
        if (!route_preview_active() && key == sf::Keyboard::Escape) {
            navigation_previous_route.reset();
            navigation_refusal.clear();
        }
        return;
    }
    if (strategic_map_visible()) {
        switch (key) {
            case sf::Keyboard::V: case sf::Keyboard::B: case sf::Keyboard::Home:
            case sf::Keyboard::Escape: case sf::Keyboard::Tab: case sf::Keyboard::H:
            case sf::Keyboard::Pause: case sf::Keyboard::Comma: case sf::Keyboard::Period:
            case sf::Keyboard::Subtract: case sf::Keyboard::Add: break;
            default: return;
        }
    }

    // Цифры выбирают оружие активного корабля
    if (key == sf::Keyboard::Escape) window.close();
    if (key == sf::Keyboard::Num1) simulation_state.set_selected_weapon(sim::WeaponType::StandardMissile);
    if (key == sf::Keyboard::Num2) simulation_state.set_selected_weapon(sim::WeaponType::HomingMissile);
    if (key == sf::Keyboard::Num3) simulation_state.set_selected_weapon(sim::WeaponType::Railgun);

    // Запятая и точка меняют ускорение времени
    if (key == sf::Keyboard::Comma || key == sf::Keyboard::Subtract) {
        if (time_warp_index > 0) {
            time_warp_index--;
        }

        show_status("Warp: " + fixed(time_warp_values[time_warp_index], 2) + "x");
    }

    if (key == sf::Keyboard::Period || key == sf::Keyboard::Add) {
        if (time_warp_index + 1 < time_warp_values.size()) {
            time_warp_index++;
        }

        show_status("Warp: " + fixed(time_warp_values[time_warp_index], 2) + "x");
    }

    // Space запускает выбранное оружие
    if (key == sf::Keyboard::Space && !paused) {
        const sim::FireResult result = simulation_state.try_fire(simulation_state.selected_weapon());
        if (!result.success) show_status(result.error);
        if (result.missile_id) {
            missile_panel_hidden = false;
        }
    }
    // Tab меняет управляемый корабль и объект камеры
    if (key == sf::Keyboard::Tab) {
        const bool map_was_visible = strategic_map_visible();
        const StrategicMapLevel previous_level = strategic_map_level;

        clear_route_preview();
        navigation_focus_beacon.reset();
        navigation_focus_station.reset();
        navigation_previous_route.reset();
        navigation_refusal.clear();
        simulation_state.cycle_active_spacecraft();
        observed_active_system_id = simulation_state.active_star_system_id_value();

        if (map_was_visible) {
            sync_strategic_map_to_active_ship(previous_level);
        } else {
            follow_ship();
        }

        show_status(std::string("Активный корабль: ") + class_name(
            simulation_state.active_spacecraft().spacecraft_class));
    }
    // F включает захват дока или отстыковку
    if (key == sf::Keyboard::F) {
        const sim::DockingResult result = simulation_state.try_toggle_docking();
        if (!result.error.empty()) show_status(result.error);
        else if (result.success) show_status(result.docked
            ? "Стыковка выполнена" : "Отстыковка выполнена");
    }
    if (key == sf::Keyboard::O) {
        const sim::OrbitalStationRead* station = simulation_state.find_nearest_station(
            camera.viewed_system_id,
            camera.position
        );

        if (station) {
            camera.follow_station(
                station->id,
                station->current_system_id,
                station->structural_origin()
            );
            show_status("Камера: СТАНЦИЯ");
        } else {
            show_status("В наблюдаемой системе нет станции");
        }
    }

    if (key == sf::Keyboard::Home) return_to_ship();
    if (key == sf::Keyboard::V) {
        navigation_search_open = false;
        toggle_local_system_map();
    }
    if (key == sf::Keyboard::B) {
        navigation_search_open = false;
        toggle_interstellar_map();
    }
    if (key == sf::Keyboard::C) {
        if (camera.mode == CameraMode::FollowShip) camera.enter_free_mode();
        else follow_ship();
    }
    if (key == sf::Keyboard::P) paused = !paused;
    if (key == sf::Keyboard::F1) diagnostics_visible = !diagnostics_visible;
    if (key == sf::Keyboard::H) help_visible = !help_visible;
    if (key == sf::Keyboard::M) missile_panel_hidden = !missile_panel_hidden;
    if (key == sf::Keyboard::G) if (presentation.gravity_control) {
            simulation_state.toggle_gravity_source(*presentation.gravity_control);
        }
    if (key == sf::Keyboard::K) {
        const sim::OrbitalStationRead* station = camera.followed_station
            ? simulation_state.find_station(*camera.followed_station)
            : simulation_state.find_nearest_station(
                simulation_state.active_spacecraft().current_system_id,
                simulation_state.active_spacecraft().body.position
            );

        if (!station) {
            show_status("Станция не найдена");
            return;
        }

        const bool was_enabled = station->stationkeeping_enabled;
        const bool enabled = simulation_state.toggle_stationkeeping(station->id);
        if (!enabled && !was_enabled) {
            show_status("Stationkeeping недоступен: некорректная цель орбиты");
            return;
        }
        show_status(enabled
            ? "Stationkeeping включён"
            : "Stationkeeping отключён");
    }
    // R повторяет seed, а N создает новый вариант сцены
    if (key == sf::Keyboard::R || key == sf::Keyboard::N) {
        const std::uint32_t seed = key == sf::Keyboard::R
            ? simulation_state.seed() : std::random_device{}();
        clear_route_preview();
        simulation_state.reset(presentation.build_world(), seed);
        refresh_session_beacon_labels();
        observed_active_system_id = simulation_state.active_star_system_id_value();
        particles.clear();
        // При открытой стратегической карте сбрасываем картографический zoom
        // (return_to_ship делает это сам) и устаревший контекст карты
        strategic_system_id = 0;
        strategic_galaxy_id = 0;
        return_to_ship();
        show_status("Сцена создана, seed " + std::to_string(seed));
    }
}

// Обрабатывает выбор маяка на карте звёздной системы
bool Application::handle_strategic_map_click(sf::Vector2i mouse) {
    if (strategic_map_level == StrategicMapLevel::StarSystem) {
        return handle_system_map_click(mouse);
    }

    if (strategic_map_level == StrategicMapLevel::Galaxy) {
        return handle_interstellar_map_click(mouse);
    }

    const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
    const sim::WorldGalaxy* best_galaxy = nullptr;
    float best_distance = 26.0f * ui_scale();

    for (const sim::WorldGalaxy& galaxy : simulation_state.atlas()) {
        const sf::Vector2f galaxy_point = interstellar_to_screen(galaxy.universe_position_ly);
        const float distance = std::hypot(galaxy_point.x - point.x, galaxy_point.y - point.y);

        if (distance <= best_distance) {
            best_galaxy = &galaxy;
            best_distance = distance;
        }
    }

    if (!best_galaxy) {
        show_status("Выберите галактику на карте вселенной");
        return true;
    }

    open_galaxy_map(best_galaxy->id);
    show_status("Галактика: ЛКМ по системе строит маршрут, колесо приближает внутрь");
    return true;
}

bool Application::handle_system_map_click(sf::Vector2i mouse) {
    const sim::WorldSystem* map_system = strategic_system();

    if (!map_system) {
        return true;
    }

    const sim::WorldSystem& system = *map_system;
    const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
    const sim::BeaconRead* best = nullptr;
    float best_distance = 18.0f * ui_scale();

    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        const sf::Vector2f beacon_point = world_to_screen(beacon.body.position);
        const float distance = std::hypot(
            beacon_point.x - point.x,
            beacon_point.y - point.y
        );

        if (distance <= best_distance) {
            best = &beacon;
            best_distance = distance;
        }
    }

    if (!best) {
        show_status("Выберите маяк на карте");
        return true;
    }

    const bool free_warp = sf::Keyboard::isKeyPressed(sf::Keyboard::LShift)
        || sf::Keyboard::isKeyPressed(sf::Keyboard::RShift);
    preview_beacon(best->id, free_warp);
    return true;
}

bool Application::handle_interstellar_map_click(sf::Vector2i mouse) {
    if (simulation_state.atlas().empty()) {
        return true;
    }

    const sim::WorldGalaxy* selected_galaxy = strategic_galaxy();

    if (!selected_galaxy) {
        return true;
    }

    const sim::WorldGalaxy& galaxy = *selected_galaxy;
    const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
    const sim::WorldSystem* best_system = nullptr;
    float best_distance = 24.0f * ui_scale();

    for (const sim::WorldSystem& system : galaxy.star_systems) {
        const sf::Vector2f system_point = interstellar_to_screen(
            system.interstellar_position_ly
        );
        const float distance = std::hypot(
            system_point.x - point.x,
            system_point.y - point.y
        );

        if (distance <= best_distance) {
            best_system = &system;
            best_distance = distance;
        }
    }

    if (!best_system) {
        show_status("Выберите систему на стратегической карте");
        return true;
    }

    const sim::BeaconRead* beacon = interstellar_beacon_for_system(*best_system);

    if (!beacon) {
        show_status("У системы нет межзвездного маяка");
        return true;
    }

    const bool free_warp = sf::Keyboard::isKeyPressed(sf::Keyboard::LShift)
        || sf::Keyboard::isKeyPressed(sf::Keyboard::RShift);
    preview_beacon(beacon->id, free_warp);

    return true;
}

// Выбирает контакт на РЛС
bool Application::handle_radar_click(sf::Vector2i mouse) {
    const sf::FloatRect bounds = radar_bounds();
    const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
    if (!bounds.contains(point)) return false;
    // Ищем ближайшую к курсору отметку астероида
    const sim::AsteroidRead* nearest = nullptr;
    float nearest_distance = 12.0f * ui_scale();
    for (const auto& asteroid : simulation_state.asteroids()) {
        if (asteroid.current_system_id != simulation_state.active_star_system_id_value()) {
            continue;
        }

        const auto contact = radar_position(asteroid.body.position);
        if (!contact) continue;
        const float dx = contact->x - point.x;
        const float dy = contact->y - point.y;
        const float distance = std::sqrt(dx * dx + dy * dy);
        if (distance < nearest_distance) {
            nearest = &asteroid;
            nearest_distance = distance;
        }
    }
    if (nearest) {
        const auto result = simulation_state.select_target(nearest->id);
        show_status(result.status == sim::TargetSelectionStatus::Acquired ? "Цель захвачена с РЛС" : "Контакт вне дальности пуска");
    }
    return true;
}

// Переключает камеру на выбранную ракету
bool Application::handle_missile_panel_click(sf::Vector2i mouse) {
    if (missile_panel_open < 0.55 || active_system_missile_count() == 0) return false;
    const sf::FloatRect bounds = missile_panel_bounds();
    const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
    if (!bounds.contains(point)) return false;
    const int row = static_cast<int>((point.y - bounds.top - 40.0f * ui_scale())
                                     / (24.0f * ui_scale()));
    if (row >= 0) {
        const std::size_t missile_index = static_cast<std::size_t>(row);

        if (const sim::MissileRead* missile = active_system_missile_at(missile_index)) {
            camera.follow_missile(
                missile->id,
                missile->current_system_id,
                missile->body.position
            );
        }
    }
    return true;
}
