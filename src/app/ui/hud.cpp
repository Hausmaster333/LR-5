#include "app/application.hpp"
#include "app/view_model.hpp"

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

// Рисует UTF-8 текст
void Application::draw_text(const std::string& text, float x, float y, float size,
              sf::Color color) {
    if (!font_loaded) return;
    sf::Text drawable;
    drawable.setFont(font);
    drawable.setString(utf8(text));
    drawable.setCharacterSize(static_cast<unsigned>(size));
    drawable.setFillColor(color);
    drawable.setPosition(x, y);
    window.draw(drawable);
}

// Рисует панель интерфейса
void Application::draw_panel(float x, float y, float width, float height, sf::Color color) {
    sf::RectangleShape panel({width, height});
    panel.setPosition(x, y);
    panel.setFillColor(color);
    panel.setOutlineThickness(1.0f);
    panel.setOutlineColor(sf::Color(60, 105, 135, 190));
    window.draw(panel);
}

sf::FloatRect Application::route_preview_panel_bounds() const {
    const auto size = window.getSize();
    const float scale = ui_scale();
    const float margin = 14.0f * scale;
    const float height = 100.0f * scale;
    return {margin, std::max(margin, size.y - height - margin),
        std::max(0.0f, size.x - 2.0f * margin), height};
}

sf::FloatRect Application::route_preview_confirm_bounds() const {
    const auto bounds = route_preview_panel_bounds();
    const float scale = ui_scale();
    const float width = std::min(152.0f * scale, bounds.width * 0.30f);
    return {bounds.left + bounds.width - width - 12.0f * scale,
        bounds.top + 44.0f * scale, width, 39.0f * scale};
}

sf::FloatRect Application::route_preview_option_bounds(std::size_t index) const {
    const auto bounds = route_preview_panel_bounds();
    const auto confirm = route_preview_confirm_bounds();
    const float scale = ui_scale();
    const float left = bounds.left + 12.0f * scale;
    const float width = std::max(0.0f, confirm.left - left - 12.0f * scale)
        / std::max<std::size_t>(1, navigation.routes.size());
    return {left + index * width, bounds.top + 44.0f * scale, width, 39.0f * scale};
}

// Возвращает границы панели РЛС
sf::FloatRect Application::radar_bounds() const {
    const float scale = ui_scale();
    const float size = 300.0f * scale;

    return {static_cast<float>(window.getSize().x) - size - 12.0f * scale, 12.0f * scale, size, size};
}

// Проецирует мировую точку на РЛС
std::optional<sf::Vector2f> Application::radar_position(const sim::Vec2& world) const {
    const double range = simulation_state.active_spacecraft().radar_range;
    const sim::Vec2 relative = world - simulation_state.active_spacecraft().body.position;

    if (relative.length_squared() > range * range) return std::nullopt;

    const sf::FloatRect bounds = radar_bounds();
    const sf::Vector2f center(bounds.left + bounds.width * 0.5f, bounds.top + bounds.height * 0.5f);
    const double scale = bounds.width * 0.46 / range;

    return sf::Vector2f(
        static_cast<float>(center.x + relative.x * scale),
        static_cast<float>(center.y - relative.y * scale)
    );
}

// Рисует отметку на РЛС
void Application::draw_radar_blip(const sim::Vec2& world, float radius, sf::Color color) {
    const auto position = radar_position(world);
    if (!position) return;

    sf::CircleShape blip(radius * ui_scale(), 16);
    blip.setOrigin(blip.getRadius(), blip.getRadius());
    blip.setPosition(*position);
    blip.setFillColor(color);
    window.draw(blip, sf::BlendAdd);
}

// Рисует РЛС и ее контакты
void Application::draw_radar() {
    if (!simulation_state.active_spacecraft().physically_present()) return;
    const sf::FloatRect bounds = radar_bounds();
    const sf::Vector2f center(bounds.left + bounds.width * 0.5f, bounds.top + bounds.height * 0.5f);
    const float radius = bounds.width * 0.47f;
    // Рисуем экран и кольца дальности
    sf::CircleShape screen(radius, 96);
    screen.setOrigin(radius, radius);
    screen.setPosition(center);
    screen.setFillColor(sf::Color(5, 26, 22, 225));
    screen.setOutlineThickness(2.0f);
    screen.setOutlineColor(sf::Color(70, 190, 130));
    window.draw(screen);
    for (int i = 1; i <= 4; ++i) {
        sf::CircleShape ring(radius * i / 4.0f, 72);
        ring.setOrigin(ring.getRadius(), ring.getRadius());
        ring.setPosition(center);
        ring.setFillColor(sf::Color::Transparent);
        ring.setOutlineThickness(1.0f);
        ring.setOutlineColor(sf::Color(55, 150, 105, 65));
        window.draw(ring);
    }
    // Шлейф лучей имитирует вращающийся сканер
    const double scan = visual_time * 1.8;
    for (int i = 14; i >= 0; --i) {
        const double angle = scan - i * 0.04;
        const sf::Vertex ray[]{sf::Vertex(center, sf::Color(60, 255, 155, 12)),
            sf::Vertex({center.x + static_cast<float>(std::cos(angle) * radius),
                        center.y + static_cast<float>(std::sin(angle) * radius)},
                       sf::Color(60, 255, 155, static_cast<sf::Uint8>(35 + (14 - i) * 8)))};
        window.draw(ray, 2, sf::Lines, sf::BlendAdd);
    }

    // Наносим станцию, корабли, цели и боеприпасы
    const std::uint32_t active_system_id = simulation_state.active_spacecraft()
        .current_system_id;

    for (const sim::OrbitalStationRead& station : simulation_state.stations()) {
        if (station.current_system_id != active_system_id) {
            continue;
        }

        draw_radar_blip(station.body.position, 5.0f, sf::Color(180, 130, 255));

        for (const auto& port : station.ports) {
            if (port.occupied_ship) {
                draw_radar_blip(
                    station.world_point(port.local_position),
                    2.0f,
                    sf::Color(255, 165, 65)
                );
            }
        }
    }
    for (const auto& ship : simulation_state.spacecrafts()) {
        if (ship.physically_present_in(simulation_state.active_star_system_id_value())
            && ship.id != simulation_state.active_spacecraft_id_value()) {
            draw_radar_blip(ship.body.position, 3.4f, sf::Color(105, 225, 255));
        }
    }
    for (const auto& asteroid : simulation_state.asteroids()) {
        if (asteroid.current_system_id != simulation_state.active_star_system_id_value()) {
            continue;
        }

        const bool selected = simulation_state.selected_target() == asteroid.id;
        const sf::Color color = selected ? sf::Color(255, 75, 70)
            : asteroid.motion == sim::AsteroidMotion::Static ? sf::Color(155, 180, 165)
            : asteroid.motion == sim::AsteroidMotion::Inertial ? sf::Color(255, 180, 75)
            : sf::Color(75, 210, 235);
        draw_radar_blip(asteroid.body.position, selected ? 3.7f : 2.1f, color);
    }
    for (const auto& missile : simulation_state.missiles()) {
        if (missile.current_system_id != simulation_state.active_star_system_id_value()) {
            continue;
        }

        draw_radar_blip(missile.body.position, 1.8f, sf::Color(90, 230, 255));
    }
    for (const auto& projectile : simulation_state.projectiles()) {
        if (projectile.current_system_id != simulation_state.active_star_system_id_value()) {
            continue;
        }

        draw_radar_blip(projectile.body.position, 1.3f, sf::Color(235, 250, 255));
    }
    sf::ConvexShape own(3);
    own.setPoint(0, {center.x + 7.0f * ui_scale(), center.y});
    own.setPoint(1, {center.x - 5.0f * ui_scale(), center.y - 5.0f * ui_scale()});
    own.setPoint(2, {center.x - 5.0f * ui_scale(), center.y + 5.0f * ui_scale()});
    own.setFillColor(sf::Color(120, 255, 185));
    window.draw(own);
    draw_text("РЛС " + fixed(simulation_state.active_spacecraft().radar_range / 1'000.0, 0)
             + " км", bounds.left + 9.0f * ui_scale(), bounds.top + 7.0f * ui_scale(),
             14.0f * ui_scale(), sf::Color(120, 245, 180));
}

// Возвращает имя режима камеры
std::string Application::camera_label() const {
    if (camera.mode == CameraMode::FollowShip) return "КОРАБЛЬ";
    if (camera.mode == CameraMode::FollowStation) return "СТАНЦИЯ";
    if (camera.mode == CameraMode::FollowMissile) return "РАКЕТА";
    if (camera.mode == CameraMode::StrategicMap
        && strategic_map_level == StrategicMapLevel::StarSystem) return "СИСТЕМА";
    if (camera.mode == CameraMode::StrategicMap
        && strategic_map_level == StrategicMapLevel::Galaxy) return "ГАЛАКТИКА";
    if (camera.mode == CameraMode::StrategicMap) return "ВСЕЛЕННАЯ";
    return "СВОБОДНАЯ";
}

// Рисует телеметрию станции
void Application::draw_station_hud() {
    const sim::OrbitalStationRead* station_pointer = camera.followed_station
        ? simulation_state.find_station(*camera.followed_station)
        : nullptr;

    if (!station_pointer) {
        return;
    }

    const sim::OrbitalStationRead& station = *station_pointer;
    const sim::StationTelemetry& telemetry = station.telemetry;
    const sim::SpacecraftRead& active_ship = simulation_state.active_spacecraft();
    const float scale = ui_scale();
    const float x = 12.0f * scale;
    const float y = 12.0f * scale;
    const float width = 445.0f * scale;
    const float height = 279.0f * scale;

    draw_panel(x, y, width, height, sf::Color(9, 15, 28, 225));

    const auto line = [&](const std::string& text, int index, sf::Color color) {
        draw_text(text, x + 12.0f * scale, y + (10.0f + index * 23.0f) * scale, 15.0f * scale, color);
    };

    line(station.name + " — КАМЕРА [O]", 0, sf::Color(120, 225, 255));
    line("Масса комплекса: " + fixed(station.body.mass / 1.0e9, 3) + " млн т", 1, sf::Color(210, 220, 235));
    line("Топливо коррекции: " + fixed(station.stationkeeping_fuel_mass / 1.0e9, 3) + " млн т", 2, sf::Color(210, 220, 235));
    line("Абсолютная скорость: " + fixed(station.body.velocity.length(), 2) + " м/с", 3, sf::Color(210, 220, 235));
    line("Угол / угл. скорость: " + fixed(station.body.angle * 180.0 / sim::constants::pi, 3) + "° / "
        + fixed(station.body.angular_velocity * 180.0  / sim::constants::pi, 4) + "°/с", 4, sf::Color(210, 220, 235));
    line("Коррекция: "
         + std::string(stationkeeping_name(telemetry.stationkeeping_state)),
         5, telemetry.stationkeeping_state == sim::StationkeepingState::Correcting
         ? sf::Color(255, 210, 90) : sf::Color(120, 235, 155));
    line("Орбита a/e: " + fixed(telemetry.orbit.semi_major_axis / 1.0e3, 3)
         + " км / " + fixed(telemetry.orbit.eccentricity, 8),
         6, sf::Color(210, 220, 235));
    line("Стабилизация: " + engineering(
             telemetry.attitude_control_torque, "N·m"
         ) + " / " + fixed(telemetry.attitude_control_mass_flow, 3)
         + " кг/с", 7, sf::Color(180, 205, 235));
    line("Активный корабль: " + ship_label(active_ship),
         8, sf::Color(165, 185, 210));
    line("Home — корабль, Tab — наблюдение, K — коррекция",
         9, sf::Color(155, 175, 200));

    if (diagnostics_visible) draw_diagnostics();
    if (help_visible) draw_help();
    if (paused) draw_centered("ПАУЗА", sf::Color(255, 220, 90));
    if (!active_ship.alive()) {
        draw_centered("КОРАБЛЬ УНИЧТОЖЕН · TAB ДЛЯ НАБЛЮДЕНИЯ", sf::Color(255, 85, 65));
    }

    if (status_timer > 0.0) {
        draw_text(
            status_message,
            x + width + 12.0f * scale,
            y,
            16.0f * scale,
            sf::Color(255, 215, 95)
        );
    }
}

// Рисует HUD корабля
void Application::draw_hud() {
    if (camera.mode == CameraMode::FollowStation) {
        draw_station_hud();
        return;
    }

    const auto& ship = simulation_state.active_spacecraft();
    const float scale = ui_scale();
    const float x = 12.0f * scale;
    const float y = 12.0f * scale;
    const float width = 430.0f * scale;
    const float height = 370.0f * scale;
    draw_panel(x, y, width, height, sf::Color(9, 15, 28, 225));
    const auto line = [&](const std::string& text, int index, sf::Color color = sf::Color(210, 220, 235)) {
        draw_text(text, x + 12.0f * scale, y + (10.0f + index * 23.0f) * scale,
                 15.0f * scale, color);
    };
    line(ship_label(ship), 0, sf::Color(105, 215, 255));
    line("HP: " + fixed(ship.hit_points, 0) + " / " + fixed(ship.maximum_hit_points, 0), 1,
         ship.hit_points > ship.maximum_hit_points * 0.3 ? sf::Color(130, 235, 145)
                                                      : sf::Color(255, 90, 90));
    line("Масса: " + fixed(ship.total_mass() / 1000.0, 2) + " т", 2);
    line(ship.maximum_fuel_mass > 0
        ? "Топливо: " + fixed(ship.fuel_mass / 1000.0, 2) + " / " + fixed(ship.maximum_fuel_mass / 1000.0, 2) + " т"
        : "Баки не установлены", 3);
    const double displayed_speed = ship.body.velocity.length();
    const sim::Vec2 circular_velocity = simulation_state.circular_orbit_velocity_at(
        ship.current_system_id, ship.body.position
    );
    const double circular_speed = circular_velocity.length();
    const double circular_error = (
        ship.body.velocity - circular_velocity
    ).length();
    line("Абсолютная скорость: " + fixed(displayed_speed, 1) + " м/с", 4);
    std::string ammo;
    if (ship.supports_weapon(sim::WeaponType::StandardMissile))
        ammo += "  STD " + std::to_string(ship.standard_ammo);
    if (ship.supports_weapon(sim::WeaponType::HomingMissile))
        ammo += "  HOM " + std::to_string(ship.homing_ammo);
    if (ship.supports_weapon(sim::WeaponType::Railgun))
        ammo += "  RG " + std::to_string(ship.railgun_ammo);
    if (ammo.empty()) {
        line("Вооружение не установлено", 5);
    } else {
        line("Боезапас" + ammo, 5);
        const auto* selected = ship.supports_weapon(ship.selected_weapon)
            ? weapon_name(ship.selected_weapon) : "выберите тип";
        line(std::string("Оружие [1/2/3]  ") + selected, 6,
             ship.selected_weapon == sim::WeaponType::Railgun ? sf::Color(170, 220, 255)
             : ship.selected_weapon == sim::WeaponType::HomingMissile ? sf::Color(65, 235, 255)
                                                                    : sf::Color(255, 205, 75));
    }
    std::string target = "Цель: нет";
    if (simulation_state.selected_target()) target = "Цель #" + std::to_string(*simulation_state.selected_target())
        + "  " + fixed(simulation_state.selected_target_distance() / 1000.0, 2) + " км  "
        + (simulation_state.selected_target_in_range() ? "LOCKED" : "OUT OF RANGE");
    line(target, 7, simulation_state.selected_target_in_range() ? sf::Color(70, 225, 255)
                                                        : sf::Color(180, 175, 160));
    const sim::DockingSolution docking = simulation_state.docking_solution();
    if (ship.docked()) {
        line("СТЫКОВКА: ЗАФИКСИРОВАН", 8, sf::Color(80, 245, 135));
    } else if (docking.has_port) {
        const bool capture_zone = docking.distance <= 250.0
            && docking.relative_speed <= 25.0
            && docking.relative_angular_speed <= 20.0
                * sim::constants::pi / 180.0
            && docking.orientation_error <= 75.0 * sim::constants::pi / 180.0;
        std::string docking_text = "Док " + std::to_string(docking.port_id)
            + ": D " + fixed(docking.distance, 0) + "м  V "
            + fixed(docking.relative_speed, 1) + "  A "
            + fixed(docking.orientation_error * 180.0 / sim::constants::pi, 1)
            + "°  угл. ск. " + fixed(docking.relative_angular_speed * 180.0
            / sim::constants::pi, 1) + "°/с";
        if (ship.docking_assist) docking_text += "  SOFT CAPTURE";
        else if (capture_zone) docking_text += "  [F] ЗАХВАТ";
        line(docking_text, 8, docking.can_dock ? sf::Color(80, 245, 135)
            : capture_zone ? sf::Color(80, 220, 255) : sf::Color(245, 195, 75));
    } else line("Совместимый свободный док: нет", 8);
    line("Vкруг: " + fixed(circular_speed, 1) + " м/с  разн.: "
         + fixed(circular_error, 2) + " м/с", 9);
    line("Время ×" + fixed(time_warp_values[time_warp_index], 2) + "x  T: "
         + fixed(simulation_state.time(), 1) + " с", 10,
         sf::Color(120, 225, 255));
    const auto flight = app::warp_presentation(ship.warp_drive, simulation_state.tick());
    const double warp_progress = 100.0 * flight.progress;
    const std::string warp_text = ship.warp_drive.active()
        ? "Варп-прыжок: " + std::string(warp_state_name(ship.warp_drive.execution.state))
            + " " + fixed(warp_progress, 0) + "%"
        : !ship.energy ? "Варп-привод не установлен"
        : ship.warp_available() ? "Варп-привод в ожидании" : "Варп-привод повреждён";
    const auto warp_issue = [&]() -> const char* {
        switch (ship.warp_drive.execution.issue) {
            case sim::WarpIssue::Cancelled: return "отменён до входа";
            case sim::WarpIssue::ShipUnavailable: return "корабль недоступен";
            case sim::WarpIssue::DepartureChanged: return "вход недоступен";
            case sim::WarpIssue::NoFeasibleRoute: return "допустимый обход не найден";
            case sim::WarpIssue::Storm: return "Варп-шторм";
            case sim::WarpIssue::GateClosed: return "Переход закрыт";
            case sim::WarpIssue::AccessDenied: return "Нет допуска к переходу";
            case sim::WarpIssue::InsufficientResources: return "Не хватает ресурсов";
            case sim::WarpIssue::WaitingExit: return "ожидание безопасного выхода";
            case sim::WarpIssue::None: return nullptr;
        }
        return nullptr;
    }();
    line(warp_issue ? std::string("Варп-прыжок: ") + warp_issue : warp_text, 11,
         ship.warp_drive.active() ? sf::Color(95, 235, 255) : sf::Color(160, 175, 190));
    const sim::WorldSystem* viewed_system = simulation_state.find_star_system(
        camera.viewed_system_id
    );
    const sim::WorldSystem* controlled_system = simulation_state.find_star_system(
        ship.current_system_id
    );
    const std::string context = viewed_system && controlled_system
        && viewed_system->id != controlled_system->id
        ? "Наблюдение: " + viewed_system->name
            + " / Управление: " + controlled_system->name
        : "Камера: " + camera_label();
    line(context, 12);
    line("Tab наблюдение, F7 стратегия, P пауза", 13, sf::Color(155, 175, 200));
    line("Home полёт, V система, B атлас, H помощь", 14,
         sf::Color(155, 175, 200));

    if (diagnostics_visible) draw_diagnostics();
    if (help_visible) draw_help();
    if (paused) draw_centered("ПАУЗА", sf::Color(255, 220, 90));
    if (!ship.alive()) draw_centered("КОРАБЛЬ УНИЧТОЖЕН · TAB ДЛЯ НАБЛЮДЕНИЯ",
                                    sf::Color(255, 85, 65));
    if (status_timer > 0.0) {
        draw_text(status_message, x + width + 12.0f * scale, y, 16.0f * scale,
                 sf::Color(255, 215, 95));
    }
}

// Рисует панель диагностики
void Application::draw_diagnostics() {
    const float scale = ui_scale();
    const float width = 430.0f * scale;
    const float x = window.getSize().x - width - 12.0f * scale;
    const float y = 322.0f * scale;
    draw_panel(x, y, width, 350.0f * scale, sf::Color(8, 14, 27, 230));
    const auto& t = simulation_state.telemetry();
    const sim::OrbitalStationRead* station = camera.followed_station
        ? simulation_state.find_station(*camera.followed_station)
        : simulation_state.find_nearest_station(
            simulation_state.active_spacecraft().current_system_id,
            simulation_state.active_spacecraft().body.position
        );
    const sim::StationTelemetry empty_station_telemetry;
    const sim::StationTelemetry& st = station
        ? station->telemetry
        : empty_station_telemetry;
    const double stationkeeping_acceleration = st.stationkeeping_force.length()
        / std::max(station ? station->body.mass : 1.0, 1.0);
    const std::uint32_t system_id = camera.viewed_system_id;
    const std::size_t asteroid_count = static_cast<std::size_t>(std::count_if(
        simulation_state.asteroids().begin(),
        simulation_state.asteroids().end(),
        [system_id](const sim::AsteroidRead& asteroid) {
            return asteroid.current_system_id == system_id;
        }
    ));
    const std::size_t projectile_count = static_cast<std::size_t>(std::count_if(
        simulation_state.projectiles().begin(),
        simulation_state.projectiles().end(),
        [system_id](const sim::ProjectileRead& projectile) {
            return projectile.current_system_id == system_id;
        }
    ));
    const auto sampled = [&](std::string value) {
        return t.available() ? value : std::string("—");
    };
    const std::array<std::string, 12> lines{{
        t.available() ? "F1 — ДИАГНОСТИКА" : "F1 — ДИАГНОСТИКА · НЕТ ЗАМЕРА",
        "Сила: " + sampled(engineering(t.net_force.length(), "N")),
        "Ускорение: " + sampled(fixed(t.acceleration.length(), 5) + " м/с²"),
        "Момент: " + sampled(engineering(t.net_torque, "N·m")),
        "Тяга W/Q/E/S: " + sampled(fixed(t.central_thrust / 1000.0, 0) + "/"
            + fixed(t.left_thrust / 1000.0, 0) + "/" + fixed(t.right_thrust / 1000.0, 0)
            + "/" + fixed(t.retro_thrust / 1000.0, 0) + " кН"),
        "Гравитация: " + sampled(fixed(t.gravity_acceleration.length(), 7) + " м/с²"),
        "Коррекция: " + std::string(stationkeeping_name(st.stationkeeping_state))
            + "  a=" + fixed(stationkeeping_acceleration, 6) + " м/с²",
        "Тяга/расход: " + engineering(st.stationkeeping_force.length(), "N")
            + " / " + fixed(st.stationkeeping_mass_flow, 3) + " кг/с",
        "Ориентация: " + engineering(st.attitude_control_torque, "N·m")
            + " / " + fixed(st.attitude_control_mass_flow, 3) + " кг/с",
        "Топливо коррекции: "
            + fixed(station ? station->stationkeeping_fuel_mass / 1.0e6 : 0.0, 2)
            + " тыс. т",
        "Орбита a/e: " + fixed(st.orbit.semi_major_axis / 1.0e3, 3)
            + " км / " + fixed(st.orbit.eccentricity, 8),
        "Объекты A/M/P: " + std::to_string(asteroid_count) + "/"
            + std::to_string(active_system_missile_count()) + "/"
            + std::to_string(projectile_count) + "  FPS " + fixed(frames_per_second, 0)
    }};
    for (std::size_t i = 0; i < lines.size(); ++i) {
        draw_text(lines[i], x + 12.0f * scale, y + (8.0f + i * 25.0f) * scale,
                 14.0f * scale, i == 0 ? sf::Color(110, 215, 255)
                                                           : sf::Color(205, 215, 230));
    }
}

// Рисует памятку по управлению
void Application::draw_help() {
    const float scale = ui_scale();
    const float width = 690.0f * scale;
    const auto& ship = simulation_state.active_spacecraft();
    std::vector<std::string> lines{"УПРАВЛЕНИЕ", "Home — полёт, F6 или Tab — наблюдение, F7 — стратегия"};
    if (!ship.engines.empty()) {
        lines.emplace_back("W — тяга, S — реверс, A/D — вектор тяги, Q/E — поворот");
    }
    if (ship.supports_weapon(sim::WeaponType::StandardMissile)
        || ship.supports_weapon(sim::WeaponType::HomingMissile)
        || ship.supports_weapon(sim::WeaponType::Railgun)) {
        lines.emplace_back("1/2/3 — выбор установленного оружия, Space — огонь");
        lines.emplace_back("ЛКМ — выбор цели");
    }
    if (ship.docked() || simulation_state.docking_solution().has_port)
        lines.emplace_back("F — стыковка или отстыковка");
    lines.emplace_back("O — станция, C — свободная камера");
    lines.emplace_back("ПКМ или стрелки — перемещение, колесо — масштаб");
    lines.emplace_back("V — карта системы, B — атлас");
    lines.emplace_back("Запятая и точка — скорость симуляции, P — пауза");
    lines.emplace_back("F1 — телеметрия, H — закрыть помощь");
    const float height = (26.f * lines.size() + 24.f) * scale;
    const float x = (window.getSize().x - width) * 0.5f;
    const float y = (window.getSize().y - height) * 0.5f;
    draw_panel(x, y, width, height, sf::Color(6, 12, 24));
    for (std::size_t i = 0; i < lines.size(); ++i) {
        draw_text(lines[i], x + 16.0f * scale, y + (10.0f + i * 26.0f) * scale,
                 (i == 0 ? 19.0f : 14.0f) * scale,
                 i == 0 ? sf::Color(105, 215, 255) : sf::Color(205, 215, 230));
    }
}

// Рисует сообщение по центру
void Application::draw_centered(const std::string& text, sf::Color color) {
    if (!font_loaded) return;
    sf::Text drawable;
    drawable.setFont(font);
    drawable.setString(utf8(text));
    drawable.setCharacterSize(static_cast<unsigned>(26 * ui_scale()));
    drawable.setFillColor(color);
    const sf::FloatRect bounds = drawable.getLocalBounds();
    const sf::Vector2f center = screen_center();
    drawable.setPosition(center.x - bounds.width * 0.5f, center.y - 50.0f);
    window.draw(drawable);
}

// Возвращает границы панели ракет
sf::FloatRect Application::missile_panel_bounds() const {
    const float scale = ui_scale();
    const float width = 450.0f * scale;
    const float height = (42.0f + 24.0f * active_system_missile_count()) * scale;
    const float target_x = window.getSize().x - width - 12.0f * scale;
    const float x = target_x + static_cast<float>((1.0 - missile_panel_open) * (width + 20.0));
    const float y = std::max(320.0f * scale, window.getSize().y - height - 18.0f * scale);
    return {x, y, width, height};
}

// Рисует панель активных ракет
void Application::draw_missile_panel() {
    const std::size_t missile_count = active_system_missile_count();

    if (missile_panel_open <= 0.01 || missile_count == 0) return;
    const float scale = ui_scale();
    const sf::FloatRect bounds = missile_panel_bounds();
    draw_panel(bounds.left, bounds.top, bounds.width, bounds.height, sf::Color(8, 15, 28, 235));
    draw_text("АКТИВНЫЕ РАКЕТЫ [M]", bounds.left + 10.0f * scale,
             bounds.top + 8.0f * scale, 15.0f * scale,
             sf::Color(95, 220, 255));
    for (std::size_t i = 0; i < missile_count; ++i) {
        const sim::MissileRead* missile_pointer = active_system_missile_at(i);

        if (!missile_pointer) {
            continue;
        }

        const sim::MissileRead& missile = *missile_pointer;
        const float y = bounds.top + (40.0f + i * 24.0f) * scale;
        const double initial_fuel = std::max(missile.initial_fuel_mass, 1e-9);
        const std::string state = missile.guidance_state == sim::GuidanceState::Tracking ? "TRACKING"
            : missile.guidance_state == sim::GuidanceState::Lost ? "LOST"
            : missile.actual_thrust > 0.0 ? "BOOST" : "BALLISTIC";
        const std::string line = "#" + std::to_string(missile.id)
            + (missile.type == sim::MissileType::Homing ? " HOM" : " STD")
            + " F:" + fixed(100.0 * missile.fuel_mass / initial_fuel, 0) + "% V:"
            + fixed(missile.body.velocity.length(), 0) + " T:" + fixed(missile.age, 1)
            + " ->" + (missile.target ? std::to_string(*missile.target) : "-") + " " + state;
        draw_text(line, bounds.left + 9.0f * scale, y,
                 12.0f * scale, sf::Color(205, 220, 230));
    }
}

void Application::draw_route_preview_panel() {
    if (!navigation.has_preview() || !font_loaded) return;

    const auto bounds = route_preview_panel_bounds();
    const float scale = ui_scale();
    const sf::Color paper(238, 233, 218);
    const sf::Color muted(173, 175, 168);
    const sf::Color backplate(21, 24, 23, 249);
    const auto fill = [&](sf::FloatRect area, sf::Color color) {
        sf::RectangleShape shape({area.width, area.height});
        shape.setPosition(area.left, area.top);
        shape.setFillColor(color);
        window.draw(shape);
    };
    const auto fit = [&](std::string value, float x, float y, float width, float pixels,
                         sf::Color color) {
        sf::Text text;
        text.setFont(font);
        text.setCharacterSize(std::max(1u, static_cast<unsigned>(pixels * scale)));
        text.setFillColor(color);
        text.setPosition(x, y);
        const auto label = utf8(value);
        auto shown = label;
        text.setString(shown);
        while (shown.getSize() != 0 && text.getLocalBounds().width > width) {
            shown.erase(shown.getSize() - 1);
            text.setString(shown + sf::String(L"…"));
        }
        if (text.getLocalBounds().width <= width) window.draw(text);
    };
    fill(bounds, backplate);
    fill({bounds.left, bounds.top, bounds.width, 1.0f}, sf::Color(110, 115, 107));
    const auto x = bounds.left + 12.0f * scale;
    auto destination = navigation.destination ? beacon_short_name(*navigation.destination) : "Цель";
    const auto confirm = route_preview_confirm_bounds();
    fit("Маршрут · " + destination, x, bounds.top + 8.0f * scale,
        confirm.left - x - 12.0f * scale, 19.0f, paper);
    fit("Esc · отмена", confirm.left, bounds.top + 11.0f * scale,
        confirm.width, 14.0f, muted);
    for (std::size_t index = 0; index < navigation.routes.size(); ++index) {
        auto slot = route_preview_option_bounds(index);
        const bool selected = index == navigation.selected;
        const auto& route = navigation.routes[index];
        slot.width = std::max(0.0f, slot.width - 6.0f * scale);
        if (selected) {
            fill(slot, sf::Color(53, 56, 49));
            fill({slot.left, slot.top, 2.0f, slot.height}, paper);
        }
        const float left = slot.left + 7.0f * scale;
        const float available = slot.width - 13.0f * scale;
        fit(std::to_string(index + 1) + " · " + route_kind_text(route),
            left, slot.top + 1.0f * scale, available, 14.0f, selected ? paper : muted);
        double energy = 0.0;
        for (const auto& leg : route.legs) energy += leg.quote.metrics.use.energy_j;
        fit(fixed(route.total_estimated_time, 1) + " с · " + engineering(energy, "Дж")
                + " · Риск " + fixed(route.total_risk, 2),
            left, slot.top + 19.0f * scale, available, 12.0f, muted);
    }
    fill(confirm, paper);
    fit("Enter · Запуск", confirm.left + 9.0f * scale, confirm.top + 8.0f * scale,
        confirm.width - 16.0f * scale, 15.0f, backplate);
}
