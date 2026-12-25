#include "sim/agents/agent_simulation.hpp"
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

// Для тяги важна позиция клавиши, даже если изменена раскладка.
void Application::update_flight_keys(const sf::Event& event) {
    if (event.type == sf::Event::LostFocus) {
        flight_keys = {};
        return;
    }
    const bool down = event.type == sf::Event::KeyPressed;
    if (!down && event.type != sf::Event::KeyReleased) return;
    if (down && (observer_mode != ObserverMode::Off || strategic_map_visible() ||
                 navigation.search_open || simulation_state.active_spacecraft().warp_drive.active())) return;
    using Scan = sf::Keyboard::Scan;
    switch (event.key.scancode) {
        case Scan::W: flight_keys.central_engine = down; break;
        case Scan::S: flight_keys.retro_engine = down; break;
        case Scan::Q: flight_keys.left_engine = down; break;
        case Scan::E: flight_keys.right_engine = down; break;
        case Scan::A: flight_keys.gimbal_left = down; break;
        case Scan::D: flight_keys.gimbal_right = down; break;
        default: break;
    }
}

sim::ControlState Application::read_controls() const {
    if (observer_mode != ObserverMode::Off || strategic_map_visible() || navigation.search_open) return {};
    const auto& ship = simulation_state.active_spacecraft();
    if (!ship.alive() || ship.docked() || ship.docking_assist || ship.warp_drive.active()) return {};
    return flight_keys;
}

// Обрабатывает события SFML
void Application::process_events() {
    sf::Event event{};

    // Интерфейс обрабатывает клик раньше игрового мира
    while (window.pollEvent(event)) {
        update_flight_keys(event);
        if (event.type == sf::Event::Closed) window.close();
        if (event.type == sf::Event::Resized) {
            window.setView(sf::View(sf::FloatRect(0.0f, 0.0f,
                static_cast<float>(event.size.width), static_cast<float>(event.size.height))));
        }
        if (event.type == sf::Event::KeyPressed) handle_key(event.key.code);
        if (roster.open) {
            if (event.type == sf::Event::TextEntered) handle_roster_text(event.text.unicode);
            if (event.type == sf::Event::MouseWheelScrolled && event.mouseWheelScroll.wheel == sf::Mouse::VerticalWheel) {
                const auto delta = event.mouseWheelScroll.delta;
                if (delta != 0 && !roster.rows.empty()) {
                    roster.cursor = delta > 0 ? roster.first : std::min(roster.first + roster.capacity, roster.rows.size()) - 1;
                    roster.move(delta > 0 ? -3 : 3);
                }
            }
            if (event.type != sf::Event::MouseButtonPressed || event.mouseButton.button != sf::Mouse::Left) continue;
        }
        if (event.type == sf::Event::MouseWheelScrolled) {
            const bool fast_zoom = sf::Keyboard::isKeyPressed(sf::Keyboard::LControl)
                || sf::Keyboard::isKeyPressed(sf::Keyboard::RControl);
            if (focus_move) cancel_focus();
            const bool local = !strategic_map_visible() || strategic_map_level == StrategicMapLevel::StarSystem;
            const double zoom_base = fast_zoom ? 10. : local && camera.zoom < .012 ? 2.45 : 1.7;

            if (event.mouseWheelScroll.wheel != sf::Mouse::VerticalWheel) continue;
            zoom_anchor = {event.mouseWheelScroll.x, event.mouseWheelScroll.y};
            const double impulse = std::log(zoom_base) * event.mouseWheelScroll.delta;
            camera.request_zoom(impulse);
        }
        if (event.type == sf::Event::TextEntered && handle_navigation_text(event.text.unicode)) continue;
        if (event.type == sf::Event::MouseButtonPressed && event.mouseButton.button == sf::Mouse::Left) {
            const auto click = event.mouseButton;
            if (session_click({click.x, click.y})) continue;
            const auto tabs = session_tabs();
            if (tabs.contains(static_cast<float>(click.x), static_cast<float>(click.y))) {
                const auto tab = static_cast<int>(3 * (click.x - tabs.left) / tabs.width);
                const auto mode = tab == 0 ? ObserverMode::Off : tab == 1 ? ObserverMode::Sandbox : ObserverMode::Strategy;
                if (mode != observer_mode || tab == 0) handle_key(tab == 0 ? sf::Keyboard::Home :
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
            } else if (!diagnostics_visible
                || (!handle_missile_panel_click(point) && !handle_radar_click(point))) {
                // Координаты клика относятся к наблюдаемой системе: в свободной камере
                // по чужой системе цель не выбираем (по образцу фильтрации в handle_radar_click)
                if (camera.viewed_system_id != simulation_state.active_star_system_id_value()) {
                    show_status("Выбор цели возможен только в активной системе");
                } else {
                    const auto result = simulation_state.select_target(
                        screen_to_world(point),
                        std::max(5.0, 18.0 / camera.zoom)
                    );
                    if (result.status == sim::TargetSelectionStatus::OutOfRange) {
                        show_status("Цель вне дальности: " + fixed(result.distance / 1000.0, 2) + " км");
                    }
                }
            }
        }
        if (event.type == sf::Event::MouseButtonPressed
            && event.mouseButton.button == sf::Mouse::Right) {
            cancel_focus();
            // Правая кнопка переводит камеру в свободный режим
            if (observer_mode == ObserverMode::Sandbox) detached = true;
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
            camera.position.x -= delta.x / camera.zoom;
            camera.position.y += delta.y / camera.zoom;
            last_mouse_position = current;
        }
    }
}

bool Application::handle_route_preview_panel_click(sf::Vector2i mouse) {
    if (!navigation.has_preview()) {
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

    if (route_preview_cancel_bounds().contains(point)) {
        handle_key(sf::Keyboard::Escape);
        return true;
    }
    if (route_preview_confirm_bounds().contains(point)) {
        confirm_pending_route();
        return true;
    }
    for (std::size_t index = 0; index < navigation.routes.size(); ++index) {
        if (route_preview_option_bounds(index).contains(point)) {
            select_pending_route(index);
            break;
        }
    }

    return true;
}

void Application::select_pending_route(std::size_t index) {
    if (navigation.routes.empty()) {
        return;
    }

    navigation.selected = std::min(index, navigation.routes.size() - 1);
    show_status("Маршрут " + std::to_string(navigation.selected + 1)
        + " выбран, Enter — запуск");
}

void Application::confirm_pending_route() {
    if (navigation.routes.empty() || navigation.selected >= navigation.routes.size()) {
        return;
    }

    const auto ship = simulation_state.active_spacecraft_id_value();
    const auto agent = game.civilians().inspect(ship);
    const auto& route = navigation.routes[navigation.selected];
    for (std::size_t index = 0; index < route.legs.size(); ++index) {
        if (route.implicit_at(index)) continue;
        const auto* edge = simulation_state.route_graph().find_edge(route.legs[index].edge);
        if (edge && simulation_state.passage_open(*edge, ship) && simulation_state.edge_access_for_ship(ship, *edge)) continue;
        navigation.previous_route = route;
        navigation.refusal = !edge ? "Связь маршрута недоступна" :
            simulation_state.warp_weather(*edge, ship).blocked ? "Варп-шторм" :
            !simulation_state.passage_open(*edge, ship) ? "Переход закрыт" : "Нет допуска для этого корабля";
        navigation.focus_beacon = navigation.destination;
        navigation.clear_preview();
        show_status(navigation.refusal);
        return;
    }
    const auto result = agent ? game.civilians().manual_travel(ship, agent->permit, route)
        : simulation_state.start_warp_route(route);

    if (!result.success) {
        navigation.previous_route = route;
        navigation.refusal = result.error;
        show_status(result.error);
        return;
    }

    navigation.previous_route.reset();
    navigation.refusal.clear();
    navigation.clear_preview();
    return_to_ship();
    show_status(agent ? "Запуск маршрута поставлен в очередь" : "Варп-прыжок подтверждён");
}

bool Application::handle_route_preview_key(sf::Keyboard::Key key) {
    if (!navigation.has_preview()) {
        return false;
    }

    if (key == sf::Keyboard::Escape) {
        navigation.clear_preview();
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

    if ((key == sf::Keyboard::Left || key == sf::Keyboard::Up) && navigation.selected > 0) {
        select_pending_route(navigation.selected - 1);
        return true;
    }

    if ((key == sf::Keyboard::Right || key == sf::Keyboard::Down) && navigation.selected + 1 < navigation.routes.size()) {
        select_pending_route(navigation.selected + 1);
        return true;
    }

    return false;
}

// Обрабатывает одноразовое нажатие клавиши
void Application::handle_key(sf::Keyboard::Key key) {
    if (!navigation.search_open && !roster.open && !weather_editor.open && key == sf::Keyboard::F10) {
        panels_hidden = !panels_hidden;
        return;
    }
    if (panels_hidden && (key == sf::Keyboard::Tab || key == sf::Keyboard::F9 ||
        key == sf::Keyboard::F2 || key == sf::Keyboard::Escape || key == sf::Keyboard::R)) {
        panels_hidden = false;
        if (key == sf::Keyboard::Escape) return;
    }
    if (roster.open) {
        handle_observer_key(key);
        return;
    }
    if (key == sf::Keyboard::F6 || key == sf::Keyboard::F7 || key == sf::Keyboard::Home ||
        key == sf::Keyboard::Escape || key == sf::Keyboard::B || key == sf::Keyboard::V) {
        cancel_focus();
    }
    if ((key == sf::Keyboard::P || key == sf::Keyboard::Pause) && !navigation.search_open) {
        paused = !paused;
        return;
    }
    if (observer_mode == ObserverMode::Off && !navigation.search_open && key == sf::Keyboard::Tab) {
        handle_observer_key(sf::Keyboard::F6);
        return;
    }
    const bool speed_key = key == sf::Keyboard::Comma || key == sf::Keyboard::Period ||
        key == sf::Keyboard::Subtract || key == sf::Keyboard::Add;
    if (!(speed_key && !navigation.search_open) && (handle_observer_key(key) || handle_navigation_key(key))) return;
    if (key == sf::Keyboard::J && observer_mode == ObserverMode::Off) {
        panels_hidden = help_visible = diagnostics_visible = false;
        cancel_focus();
        navigation.clear_preview();
        navigation.focus_beacon.reset();
        navigation.focus_station.reset();
        navigation.previous_route.reset();
        navigation.refusal.clear();
        const auto* galaxy = simulation_state.map_galaxy_for_system(simulation_state.active_star_system_id_value());
        if (galaxy) open_galaxy_map(galaxy->id);
        else open_system_map(simulation_state.active_star_system_id_value());
        status_timer = 0;
        return;
    }
    if (key == sf::Keyboard::F8) {
        const auto ship = simulation_state.active_spacecraft_id_value();
        if (const auto agent = game.civilians().inspect(ship)) {
            const auto next = agent->permit.owner == agents::Controller::Player
                ? agents::Controller::Agent : agents::Controller::Player;
            if (game.civilians().request_control(ship, next)) {
                navigation.clear_preview();
                show_status("Передача управления на следующем тике");
            }
        }
        return;
    }
    if (key == sf::Keyboard::F) {
        const auto ship = simulation_state.active_spacecraft_id_value();
        if (const auto agent = game.civilians().inspect(ship)) {
            const auto queued = game.civilians().manual_docking(ship, agent->permit);
            show_status(queued ? "Команда стыковки поставлена в очередь" :
                "Управление кораблём у агента: F8 для передачи");
            return;
        }
    }
    if (handle_route_preview_key(key)) {
        if (!navigation.has_preview() && key == sf::Keyboard::Escape) {
            navigation.previous_route.reset();
            navigation.refusal.clear();
        }
        return;
    }
    if (key == sf::Keyboard::Escape && (help_visible || diagnostics_visible || strategic_map_visible())) {
        if (strategic_map_visible()) return_to_ship();
        else help_visible = diagnostics_visible = false;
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
    // F включает захват дока или отстыковку
    if (key == sf::Keyboard::F) {
        const sim::DockingResult result = simulation_state.try_toggle_docking();
        if (!result.error.empty()) show_status(result.error);
        else if (result.success) show_status(result.docked
            ? "Стыковка выполнена" : "Отстыковка выполнена");
    }
    if (key == sf::Keyboard::F11 && observer_mode == ObserverMode::Off && !strategic_map_visible()) {
        const auto* system = simulation_state.find_star_system(camera.viewed_system_id);
        if (!system || system->navigation_beacons.empty()) {
            show_status("В системе нет ворот и маяков");
            return;
        }
        // Сначала показываем ворота, затем сами маяки. У каждого узла может быть несколько колец.
        using Target = std::pair<std::uint32_t, std::uint32_t>;
        std::vector<Target> targets;
        for (const auto& beacon : system->navigation_beacons)
            for (auto id : beacon.installations) targets.emplace_back(beacon.id, id);
        for (const auto& beacon : system->navigation_beacons) targets.emplace_back(beacon.id, 0);
        auto next = targets.begin();
        if (camera.mode == CameraMode::FollowInstallation) {
            next = std::ranges::find(targets, Target{camera.anchor_beacon, camera.installation});
            if (next == targets.end() || ++next == targets.end()) next = targets.begin();
        }
        cancel_focus();
        camera.enter_free_mode();
        camera.mode = CameraMode::FollowInstallation;
        camera.anchor_beacon = next->first;
        camera.installation = next->second;
        const auto* gate = camera.installation ? simulation_state.find_gate(camera.installation) : nullptr;
        const auto* beacon = simulation_state.find_beacon(camera.anchor_beacon);
        const double extent = gate ? gate->diameter() : beacon && is_interstellar_beacon(*beacon) ? 54. : 18.;
        camera.zoom = std::clamp(.60 * std::min(window.getSize().x, window.getSize().y) / extent,
            CameraController::minimum_zoom, CameraController::maximum_zoom);
        update_camera(0);
        show_status(gate ? (gate->intergalactic ? "Межгалактические ворота" : "Межзвёздные ворота")
                         : "Навигационный маяк");
        return;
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
        navigation.search_open = false;
        toggle_local_system_map();
    }
    if (key == sf::Keyboard::B) {
        navigation.search_open = false;
        toggle_interstellar_map();
    }
    if (key == sf::Keyboard::C) {
        if (camera.mode == CameraMode::FollowShip) camera.enter_free_mode();
        else follow_ship();
    }
    if (key == sf::Keyboard::F1) {
        panels_hidden = help_visible = false;
        diagnostics_visible = !diagnostics_visible;
    }
    if (key == sf::Keyboard::H && !strategic_map_visible()) {
        panels_hidden = diagnostics_visible = false;
        help_visible = !help_visible;
    }
    if (key == sf::Keyboard::M) missile_panel_hidden = !missile_panel_hidden;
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
    const auto selected = std::ranges::find_if(beacon_labels, [&](const auto& label) {
        return label.bounds.contains(point);
    });
    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        if (selected != beacon_labels.end() && selected->beacon == beacon.id) {
            best = &beacon;
            break;
        }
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
        const auto ship = simulation_state.active_spacecraft_id_value();
        if ((sf::Keyboard::isKeyPressed(sf::Keyboard::LShift) || sf::Keyboard::isKeyPressed(sf::Keyboard::RShift)) &&
            ship && !game.civilians().inspect(ship) && system.id == simulation_state.active_star_system_id_value()) {
            const auto result = simulation_state.start_expedition(ship, system.id, screen_to_world(mouse),
                {100000, 5000, 100});
            if (result.success) return_to_ship();
            show_status(result.success ? "Переход к координате" : result.error);
            return true;
        }
        show_status("Выберите маяк или Shift + ЛКМ для свободного перехода в своей системе");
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
