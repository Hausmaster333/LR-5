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
    const float width = std::min(688 * scale, size.x * .96f);
    const float height = (109 + navigation.routes.size() * 42) * scale;
    return {(size.x - width) / 2, size.y - height - 16 * scale, width, height};
}

sf::FloatRect Application::route_preview_confirm_bounds() const {
    const auto panel = route_preview_panel_bounds();
    const auto k = ui_scale();
    return {panel.left + panel.width - 211 * k, panel.top + panel.height - 49 * k, 196 * k, 36 * k};
}

sf::FloatRect Application::route_preview_cancel_bounds() const {
    const auto confirm = route_preview_confirm_bounds();
    const auto k = ui_scale();
    return {confirm.left - 145 * k, confirm.top, 136 * k, confirm.height};
}

sf::FloatRect Application::route_preview_option_bounds(std::size_t index) const {
    const auto panel = route_preview_panel_bounds();
    const auto k = ui_scale();
    return {panel.left + 15 * k, panel.top + (44 + index * 42) * k, panel.width - 30 * k, 39 * k};
}

// Возвращает границы панели РЛС
sf::FloatRect Application::radar_bounds() const {
    const float scale = ui_scale();
    const float size = std::min(190 * scale, window.getSize().y * .24f);
    return {window.getSize().x - size - 24 * scale, 113 * scale, size, size};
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
    screen.setFillColor(sf::Color(7, 18, 30, 225));
    screen.setOutlineThickness(2.0f);
    screen.setOutlineColor(sf::Color(75, 141, 185));
    window.draw(screen);
    for (int i = 1; i <= 4; ++i) {
        sf::CircleShape ring(radius * i / 4.0f, 72);
        ring.setOrigin(ring.getRadius(), ring.getRadius());
        ring.setPosition(center);
        ring.setFillColor(sf::Color::Transparent);
        ring.setOutlineThickness(1.0f);
        ring.setOutlineColor(sf::Color(76, 158, 216, 75));
        window.draw(ring);
    }
    // Шлейф лучей имитирует вращающийся сканер
    const double scan = visual_time * 1.8;
    for (int i = 14; i >= 0; --i) {
        const double angle = scan - i * 0.04;
        const sf::Vertex ray[]{sf::Vertex(center, sf::Color(79, 212, 255, 12)),
            sf::Vertex({center.x + static_cast<float>(std::cos(angle) * radius),
                        center.y + static_cast<float>(std::sin(angle) * radius)},
                       sf::Color(79, 212, 255, static_cast<sf::Uint8>(35 + (14 - i) * 8)))};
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
             + " км", bounds.left - 100 * ui_scale(), bounds.top + 10 * ui_scale(),
             14.0f * ui_scale(), sf::Color(147, 222, 250));
}

// Возвращает имя режима камеры
std::string Application::camera_label() const {
    if (camera.mode == CameraMode::FollowShip) return "КОРАБЛЬ";
    if (camera.mode == CameraMode::FollowInstallation) return camera.installation ? "ВОРОТА" : "МАЯК";
    if (camera.mode == CameraMode::FollowStation) return "СТАНЦИЯ";
    if (camera.mode == CameraMode::FollowMissile) return "РАКЕТА";
    if (camera.mode == CameraMode::StrategicMap
        && strategic_map_level == StrategicMapLevel::StarSystem) return "СИСТЕМА";
    if (camera.mode == CameraMode::StrategicMap
        && strategic_map_level == StrategicMapLevel::Galaxy) return "ГАЛАКТИКА";
    if (camera.mode == CameraMode::StrategicMap) return "ВСЕЛЕННАЯ";
    return "СВОБОДНАЯ";
}

// Рисует панель диагностики
void Application::draw_diagnostics() {
    const auto radar = radar_bounds();
    const float scale = std::min(ui_scale(), (window.getSize().y - 122 * ui_scale() - radar.top - radar.height) / 252.f);
    if (scale < .6f) return;
    const float width = 382 * scale;
    const float x = window.getSize().x - width - 24 * ui_scale();
    const float y = radar.top + radar.height + 5 * scale;
    draw_panel(x, y, width, 246 * scale, {9, 18, 31, 235});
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
        t.available() ? "Телеметрия    /    F1" : "Телеметрия    /    нет замера",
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
        draw_text(lines[i], x + 12.0f * scale, y + (8.0f + i * 19.f) * scale,
                 14.0f * scale, i == 0 ? sf::Color(110, 215, 255)
                                                           : sf::Color(205, 215, 230));
    }
}

void Application::draw_help() {
    const auto size = window.getSize();
    const float k = std::min({ui_scale(), size.x / 680.f, size.y / 560.f});
    const float x = (size.x - 628 * k) * .5f;
    const float y = (size.y - 292 * k) * .5f;
    draw_panel(x, y, 628 * k, 292 * k, {8, 17, 31, 246});
    draw_text("Управление полётом", x + 20 * k, y + 13 * k, 21 * k, {238, 233, 218});
    draw_text("H   Закрыть", x + 508 * k, y + 18 * k, 14 * k, {162, 181, 202});
    const auto row = [&](int column, int index, const char* keys, const char* action) {
        const float left = x + (20 + column * 300) * k;
        const float top = y + (58 + index * 31) * k;
        draw_text(keys, left, top, 15 * k, {246, 180, 95});
        draw_text(action, left + 91 * k, top, 15 * k, {205, 222, 239});
    };
    row(0, 0, "W / S", "Тяга / реверс");
    row(0, 1, "Q / E", "Боковые двигатели");
    row(0, 2, "W + A / D", "Вектор тяги");
    row(0, 3, "F", "Стыковка / выход");
    row(0, 4, "P", "Пауза");
    row(0, 5, "F1", "Телеметрия и РЛС");
    if (simulation_state.active_spacecraft().supports_weapon(simulation_state.selected_weapon()))
        row(0, 6, "1–3 / Space", "Оружие / огонь");
    else row(0, 6, "F10", "Скрыть панели");
    row(1, 0, "J", "Выбрать систему");
    row(1, 1, "V / B", "Система / Вселенная");
    row(1, 2, "F2", "Поиск на карте системы");
    row(1, 3, "O / F11", "Станция / ворота");
    row(1, 4, "C", "Свободная камера");
    row(1, 5, "Home", "К кораблю");
    row(1, 6, "Tab / F7", "Наблюдение / стратегия");
}

// Возвращает границы панели ракет
sf::FloatRect Application::missile_panel_bounds() const {
    const float scale = ui_scale();
    const float width = 450.0f * scale;
    const float height = (42.0f + 24.0f * active_system_missile_count()) * scale;
    const float target_x = 20 * scale;
    const float x = target_x - static_cast<float>((1.0 - missile_panel_open) * (width + 20.0));
    const float y = std::max(320.0f * scale, window.getSize().y - height - 126.0f * scale);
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
    const sf::Color muted(159, 184, 209);
    const sf::Color amber(246, 180, 95);
    const sf::Color backplate(8, 17, 31, 246);
    const sf::Vector2f mouse(sf::Mouse::getPosition(window));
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
    fill({bounds.left, bounds.top, bounds.width, scale}, {92, 152, 192});
    const auto x = bounds.left + 22 * scale;
    const auto destination = navigation.destination ? beacon_short_name(*navigation.destination) : "Цель";
    fit("Прыжок  →  " + destination, x, bounds.top + 9 * scale, bounds.width - 44 * scale, 19, paper);
    for (std::size_t index = 0; index < navigation.routes.size(); ++index) {
        const auto slot = route_preview_option_bounds(index);
        const auto& route = navigation.routes[index];
        const bool selected = index == navigation.selected;
        fill(slot, selected ? sf::Color(53, 44, 34) : slot.contains(mouse) ?
            sf::Color(28, 51, 72) : sf::Color(14, 28, 45));
        if (selected) fill({slot.left, slot.top, 3 * scale, slot.height}, amber);
        const auto y = slot.top + 9 * scale;
        std::string path = route.legs.size() == 1 ? "Напрямую" : std::to_string(route.legs.size()) + (route.legs.size() <= 4 ? " этапа" : " этапов");
        if (route.beacon_ids.size() > 2) {
            const auto via = route.beacon_ids[1];
            const auto* system = simulation_state.map_system_for_beacon(via);
            path += "  ·  через " + (system ? system->name : beacon_short_name(via));
        }
        const float split = slot.width * .49f;
        fit(std::to_string(index + 1) + "    " + path, slot.left + 12 * scale, y, split - 18 * scale, 15,
            selected ? amber : paper);
        double energy = 0;
        for (const auto& leg : route.legs) energy += leg.quote.metrics.use.energy_j;
        auto metrics = fixed(route.total_estimated_time, 1) + " с";
        if (energy > 0) metrics += "    " + engineering(energy, "Дж");
        metrics += route.total_risk > 0 ? "    Риск " + fixed(route.total_risk, 3) : "    Риск 0";
        fit(metrics, slot.left + split, y, slot.width - split - 8 * scale, 15, muted);
    }
    const auto confirm = route_preview_confirm_bounds();
    const auto cancel = route_preview_cancel_bounds();
    fill(cancel, cancel.contains(mouse) ? sf::Color(36, 61, 81) : sf::Color(20, 36, 54));
    fill(confirm, confirm.contains(mouse) ? sf::Color(255, 202, 132) : amber);
    fit("Отмена   Esc", cancel.left + 17 * scale, cancel.top + 7 * scale, cancel.width, 15, paper);
    fit("Начать прыжок   Enter", confirm.left + 13 * scale, confirm.top + 7 * scale, confirm.width - 22 * scale, 14, backplate);
    if (navigation.routes.size() > 1)
        fit("Выбор   ↑ ↓   или клик", x, confirm.top + 8 * scale, cancel.left - x, 14, muted);
}
