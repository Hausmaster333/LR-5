#include "sim/agents/agent_simulation.hpp"
#include "app/view_model.hpp"
#include "app/application.hpp"

#include <algorithm>
#include <cmath>
#include <string>

sf::FloatRect Application::jump_button_bounds() const {
    if (observer_mode != ObserverMode::Off || strategic_map_visible() || panels_hidden ||
        navigation.has_preview() || simulation_state.active_spacecraft().warp_drive.active()) return {};
    const auto size = window.getSize();
    const float scale = std::min(ui_scale(), std::max(.45f, size.x / 900.f));
    return {size.x - 214 * scale, size.y - 53 * scale, 188 * scale, 41 * scale};
}

void Application::draw_pilot_ui() {
    const auto& ship = simulation_state.active_spacecraft();
    const auto& warp = ship.warp_drive;
    const auto docking = simulation_state.docking_solution();
    const auto* system = simulation_state.find_star_system(ship.current_system_id);
    const auto* viewed = simulation_state.find_star_system(camera.viewed_system_id);
    const auto viewport = window.getSize();
    const float scale = std::min(ui_scale(), std::max(0.45f, viewport.x / 900.0f));
    const float margin = 25.0f * scale;
    const sf::Color ink(238, 233, 218);
    const sf::Color muted(173, 175, 168);
    const sf::Color accent(238, 233, 218);
    const sf::Color ready(238, 233, 218);
    const sf::Color caution(230, 172, 102);
    const sf::Color blocked(230, 172, 102);
    const auto rule = [&](float x, float y, float x_end, float y_end, sf::Color color) {
        const sf::Vertex edge[]{{{x, y}, color}, {{x_end, y_end}, color}};
        window.draw(edge, 2, sf::Lines);
    };
    const auto percent = [](double value, double maximum) {
        return maximum > 0.0 && std::isfinite(value) && std::isfinite(maximum)
            ? std::clamp(value / maximum, 0.0, 1.0) : 0.0;
    };
    const auto distance = [&](double value) {
        if (value >= 1e9) return fixed(value / 1e9, 1) + " млн км";
        if (value >= 1000.0) return fixed(value / 1000.0, 1) + " км";
        return fixed(value, 0) + " м";
    };

    std::string warp_status = "Варп не активен";
    sf::Color warp_color = muted;
    if (warp.active()) {
        const auto flight = app::warp_presentation(warp, simulation_state.tick());
        if (flight.remote()) {
            const auto [from, to] = app::transit_points(simulation_state, warp.execution);
            warp_status = from + "  →  " + to;
            if (warp.execution.entry_storm > 0) {
                warp_status += "  ·  Шторм при входе " + fixed(100 * warp.execution.entry_storm, 0) + "%";
                warp_color = caution;
            }
        } else warp_status = std::string("Варп: ") + warp_state_name(flight.phase);
        if (flight.has_progress) warp_status += "  " + fixed(flight.progress * 100.0, 0) + "%";
        if (warp.execution.entry_storm == 0) warp_color = accent;
    }
    switch (warp.execution.issue) {
        case sim::WarpIssue::Cancelled: warp_status = "Варп отменён до входа"; warp_color = caution; break;
        case sim::WarpIssue::ShipUnavailable: warp_status = "Корабль недоступен"; warp_color = blocked; break;
        case sim::WarpIssue::DepartureChanged: warp_status = "Точка входа недоступна"; warp_color = blocked; break;
        case sim::WarpIssue::NoFeasibleRoute: warp_status = "Доступный обход не найден"; warp_color = blocked; break;
        case sim::WarpIssue::Storm: warp_status = "Путь перекрыт варп-штормом"; warp_color = blocked; break;
        case sim::WarpIssue::GateClosed: warp_status = "Переход закрыт"; warp_color = blocked; break;
        case sim::WarpIssue::AccessDenied: warp_status = "Нет допуска к переходу"; warp_color = blocked; break;
        case sim::WarpIssue::InsufficientResources: warp_status = "Не хватает ресурсов для варпа"; warp_color = blocked; break;
        case sim::WarpIssue::WaitingExit: warp_status = "Ожидаем безопасного выхода"; warp_color = caution; break;
        case sim::WarpIssue::None: break;
    }

    std::string dock_status = "Нет совместимого свободного порта";
    std::string dock_guidance;
    sf::Color dock_color = muted;
    if (!ship.physically_present()) {
        dock_status.clear();
    } else if (ship.docked()) {
        dock_status = "Стыковка завершена  ·  F отстыковаться";
        dock_color = ready;
    } else if (docking.has_port) {
        dock_status = "Порт " + std::to_string(docking.port_id) + "  ·  " + distance(docking.distance);
        if (ship.docking_assist) {
            dock_guidance = "Автосближение активно  ·  F отмена";
            dock_color = accent;
        } else if (docking.can_dock) {
            dock_guidance = "Порт в допуске  ·  F стыковка";
            dock_color = ready;
        // Те же границы ручного захвата, что и в try_toggle_docking_for_ship.
        } else if (docking.distance > 250.0) {
            dock_guidance = "Подойдите на 250 м для захвата";
        } else if (docking.relative_speed > 25.0) {
            dock_guidance = "Снизьте относительную скорость до 25 м/с";
            dock_color = caution;
        } else if (docking.relative_angular_speed > 20.0 * sim::constants::pi / 180.0) {
            dock_guidance = "Снизьте относительное вращение до 20°/с";
            dock_color = caution;
        } else if (docking.orientation_error > 75.0 * sim::constants::pi / 180.0) {
            dock_guidance = "Выровняйте нос: отклонение не больше 75°";
            dock_color = caution;
        } else {
            dock_guidance = "F включить автосближение";
            dock_color = ready;
        }
    }

    const auto right = viewport.x - margin;
    const auto bottom = viewport.y - 65 * scale;
    const auto divider = sf::Color(62, 86, 108);
    sf::RectangleShape instruments({right - margin, 65 * scale});
    instruments.setPosition(margin, bottom);
    instruments.setFillColor({9, 18, 31, 220});
    window.draw(instruments);
    rule(margin, bottom, right, bottom, divider);
    if (viewport.x > 820 * scale) {
        const auto location = warp.execution.state == sim::WarpState::Transit ? std::string("Варп") : viewed && system && viewed->id != system->id
            ? "Камера: " + viewed->name : (system ? system->name : camera_label());
        draw_text(location, right - 185 * scale, 80 * scale, 17 * scale, muted);
    }
    std::string task = ship_label(ship);
    if (const auto record = game.civilians().inspection(ship.id)) {
        switch (record->role) {
            case agents::Role::Idle: task += " · Дежурство"; break;
            case agents::Role::Cargo: task += " · Грузовой рейс"; break;
            case agents::Role::Scout: task += " · Разведка"; break;
            case agents::Role::Service: task += " · Обслуживание"; break;
        }
        task += "  /  " + std::to_string(record->task);
        if (game.civilians().complete(ship.id)) task += " · Выполнено";
    }
    draw_text(task, margin, 78 * scale, 27 * scale, ink);
    double thrust = 0;
    for (const auto& engine : ship.engines) thrust += engine.actual_thrust;
    if (warp.active())
        draw_text(warp_status, margin, 114 * scale, 17 * scale, warp_color);
    else if (!player_owns_active_ship())
        draw_text("Управляет агент    ·    F8  Взять управление", margin, 114 * scale, 16 * scale, caution);
    else if (paused)
        draw_text("Пауза    ·    P  Продолжить", margin, 114 * scale, 16 * scale, caution);
    else if (camera.mode != CameraMode::FollowShip)
        draw_text("Камера вне корабля    ·    Home  К пилоту", margin, 114 * scale, 16 * scale, caution);
    else if (ship.docking_assist)
        draw_text("Автосближение    ·    F  Отменить", margin, 114 * scale, 16 * scale, caution);
    else if (thrust > 0)
        draw_text("Тяга  " + fixed(thrust / 1000., 1) + " кН", margin, 114 * scale, 17 * scale, {119, 222, 249});
    else if (warp.execution.issue != sim::WarpIssue::None)
        draw_text(warp_status, margin, 114 * scale, 17 * scale, warp_color);
    else if (status_timer > 0.0 && !status_message.empty())
        draw_text(status_message, margin, 114 * scale, 16 * scale, caution);

    else if (viewport.x > 800 * scale)
        draw_text(ship.engines.empty() ? "Нет двигателей тяги    P  Пауза"
            : "W / S  Тяга    Q / E  Поворот    W + A / D  Вектор    H  Помощь", margin, 114 * scale, 15 * scale, muted);

    const float strip = (right - margin) / 4.0f;
    const auto metric = [&](float number, const std::string& label, const std::string& value) {
        const float x = margin + number * strip;
        draw_text(label, x, bottom + 4 * scale, 13 * scale, muted);
        draw_text(value, x, bottom + 22 * scale, 20 * scale, ink);
    };
    if (warp.execution.state == sim::WarpState::Transit) {
        const auto remaining = warp.execution.transit_duration - warp.elapsed_seconds(simulation_state.tick());
        metric(0, "До выхода", remaining <= 0 ? "Ожидание" : fixed(remaining, 1) + " с");
    } else metric(0, docking.has_port && docking.distance <= 1500 ? "Скорость к порту" : "Скорость",
        fixed(docking.has_port && docking.distance <= 1500 ? docking.relative_speed : ship.body.velocity.length(), 1)
            + " м/с");
    metric(1, "Топливо", ship.maximum_fuel_mass > 0
        ? fixed(100.0 * percent(ship.fuel_mass, ship.maximum_fuel_mass), 0) + "%" : "Нет баков");
    if (ship.warp_available()) metric(2, "Варп-заряд", engineering(ship.warp_energy_j, "Дж"));
    else metric(2, "Варп-привод", ship.energy ? "Повреждён" : "Не установлен");
    if (ship.supports_weapon(ship.selected_weapon))
        draw_text(weapon_name(ship.selected_weapon), margin, 173 * scale, 15 * scale, muted);
    const auto jump = jump_button_bounds();
    if (jump.width > 0) {
        const auto hover = jump.contains(sf::Vector2f(sf::Mouse::getPosition(window)));
        draw_panel(jump.left, jump.top, jump.width, jump.height,
            hover ? sf::Color(39, 68, 91) : sf::Color(17, 36, 54));
        draw_text("J", jump.left + 14 * scale, jump.top + 9 * scale, 16 * scale, caution);
        draw_text("Варп-маршрут", jump.left + 39 * scale, jump.top + 9 * scale, 16 * scale, ink);
    } else if (warp.active()) {
        draw_text("V  Система  ·  B  Атлас", margin + 3 * strip, bottom + 19 * scale, 15 * scale, muted);
    }

    if (!ship.alive()) {
        draw_text("Судно недоступно · Tab наблюдение", margin, 145 * scale, 18 * scale, caution);
        return;
    }
    if (ship.docked()) {
        draw_text(dock_status, margin, 145 * scale, 18 * scale, dock_color);
        return;
    }
    if (!docking.has_port || docking.distance > 1500.0 || warp.active()) return;
    const auto* station = simulation_state.find_docking_host(docking.station_id);
    if (!station || station->current_system_id != camera.viewed_system_id) return;
    const auto port = std::find_if(station->ports.begin(), station->ports.end(), [&](const auto& item) {
        return item.id == docking.port_id;
    });
    if (port == station->ports.end()) return;
    const auto center = world_to_screen(station->world_point(port->local_position));
    if (center.x < margin || center.x > right || center.y < 74 * scale || center.y > bottom - 18 * scale)
        return;
    const auto ship_point = world_to_screen(ship.body.position);
    rule(ship_point.x, ship_point.y, center.x, center.y, divider);
    sf::CircleShape marker(9 * scale, 4);
    marker.setOrigin(9 * scale, 9 * scale);
    marker.setPosition(center);
    marker.setFillColor(sf::Color::Transparent);
    marker.setOutlineColor(dock_color);
    marker.setOutlineThickness(1.5f * scale);
    window.draw(marker);
    const float x = std::clamp(center.x + 16 * scale, margin, std::max(margin, right - 285 * scale));
    const float y = std::clamp(center.y + 22 * scale, 145 * scale, std::max(145 * scale, bottom - 51 * scale));
    draw_text(dock_status, x, y, 17 * scale, ink);
    if (!dock_guidance.empty()) draw_text(dock_guidance, x, y + 22 * scale, 17 * scale, dock_color);
}
