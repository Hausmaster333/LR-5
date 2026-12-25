#include "app/application.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

void Application::blend_charts(bool warp_active) {
    const auto size = window.getSize();
    if (!size.x || !size.y) return;
    if (chart_frame.getSize() != size) {
        chart_ready = false;
        chart_fade_until = 0;
    }
    // Снимок содержит только мир. Подписи интерфейса остаются резкими во время перехода.
    if (chart_ready && visual_time < chart_fade_until) {
        const double t = std::clamp((chart_fade_until - visual_time) / .35, 0.0, 1.0);
        sf::Sprite previous(chart_frame);
        previous.setColor({255, 255, 255, static_cast<sf::Uint8>(255 * t * t * (3 - 2 * t))});
        window.draw(previous);
    } else if (camera.zoom_remaining != 0 || focus_move || warp_active) {
        if (chart_frame.getSize() != size && !chart_frame.create(size.x, size.y)) return;
        chart_frame.update(window);
        chart_ready = true;
    } else {
        chart_ready = false;
    }
}

std::string Application::clock_text(travel::Tick tick) {
    const auto seconds = tick / travel::ticks_per_second;
    const auto digits = [](auto n) { return (n < 10 ? "0" : "") + std::to_string(n); };
    return digits(seconds / 3600) + ":" + digits(seconds / 60 % 60) + ":" + digits(seconds % 60);
}

namespace {
float header_scale(sf::Vector2u size, float scale) {
    return std::min(scale, size.x / 1040.f);
}

sf::FloatRect time_button(float width, float scale, unsigned index) {
    constexpr std::array<float, 5> offsets{232, 188, 152, 86, 46};
    constexpr std::array<float, 5> widths{40, 32, 62, 32, 38};
    return {width - offsets[index] * scale, 10 * scale, widths[index] * scale, 34 * scale};
}
}

sf::FloatRect Application::session_tabs() const {
    if (panels_hidden) return {};
    const auto size = window.getSize();
    const float scale = header_scale(size, ui_scale());
    return {size.x * .5f - 186 * scale, 0, 372 * scale, 55 * scale};
}

sf::FloatRect Application::scale_bar() const {
    if (session_tabs().width == 0 || weather_editor.open || roster.open ||
        navigation.search_open || navigation.has_preview()) return {};
    const auto size = window.getSize();
    const auto scale = header_scale(size, ui_scale());
    const bool pilot = observer_mode == ObserverMode::Off;
    const bool strategy_mode = observer_mode == ObserverMode::Strategy;
    const float width = std::min(528 * scale, size.x * (pilot ? .75f : .43f));
    const float top = strategy_mode ? strategy_panel_bounds().top - 48 * ui_scale() :
        size.y - (pilot ? 112 : 48) * ui_scale();
    return {(size.x - width) / 2, top, width, 34 * scale};
}

bool Application::session_click(sf::Vector2i mouse) {
    if (!font_loaded || roster.open || weather_editor.open || navigation.search_open) return false;
    const auto size = window.getSize();
    const float scale = header_scale(size, ui_scale());
    const sf::Vector2f point(mouse);
    if (panels_hidden) return true;
    const auto tabs = session_tabs();
    if (tabs.width == 0 || tabs.contains(point)) return false;
    if (point.y < tabs.height) {
        if (time_button(size.x, scale, 0).contains(point)) paused = !paused;
        if (time_button(size.x, scale, 1).contains(point) && time_warp_index) --time_warp_index;
        if (time_button(size.x, scale, 3).contains(point) && time_warp_index + 1 < time_warp_values.size())
            ++time_warp_index;
        if (time_button(size.x, scale, 4).contains(point)) panels_hidden = true;
        return true;
    }
    if (jump_button_bounds().contains(point)) {
        handle_key(sf::Keyboard::J);
        return true;
    }
    const auto bar = scale_bar();
    if (!bar.contains(point)) return false;
    focus_scale(static_cast<int>(6 * (point.x - bar.left) / bar.width));
    return true;
}

void Application::draw_session_bar() {
    const auto size = window.getSize();
    const float scale = ui_scale();
    const auto ink = sf::Color(235, 231, 217);
    const auto amber = sf::Color(246, 180, 95);
    const auto muted = sf::Color(162, 181, 202);
    const auto tabs = session_tabs();
    if (tabs.width > 0) {
        const float k = header_scale(size, scale);
        const sf::Vector2f mouse(sf::Mouse::getPosition(window));
        const auto box = [&](sf::FloatRect rect, sf::Color color) {
            sf::RectangleShape shape({rect.width, rect.height});
            shape.setPosition(rect.left, rect.top);
            shape.setFillColor(color);
            window.draw(shape);
        };
        const auto label = [&](sf::FloatRect rect, const std::string& value, float height, sf::Color color) {
            sf::Text text(sf::String::fromUtf8(value.begin(), value.end()), font, std::max(1.f, height));
            const auto bounds = text.getLocalBounds();
            if (bounds.width > rect.width - 6 * k)
                text.setScale((rect.width - 6 * k) / bounds.width, 1.f);
            text.setFillColor(color);
            text.setPosition(std::round(rect.left + (rect.width - bounds.width * text.getScale().x) / 2 - bounds.left * text.getScale().x),
                std::round(rect.top + (rect.height - height) / 2 - height * .15f));
            window.draw(text);
        };
        const auto group = [&](sf::FloatRect area, const auto& labels, unsigned selected, float height) {
            const float width = area.width / labels.size();
            for (unsigned i = 0; i < labels.size(); ++i) {
                sf::FloatRect cell{area.left + width * i, area.top, width, area.height};
                if (cell.contains(mouse)) box(cell, {74, 103, 133, 84});
                if (i == selected) {
                    box(cell, {243, 163, 67, 18});
                    box({cell.left, cell.top + cell.height - 2 * k, width, 2 * k}, amber);
                }
                label(cell, labels[i], height, i == selected ? amber : muted);
            }
        };
        box({0, 0, static_cast<float>(size.x), tabs.height}, {7, 14, 26, 235});
        box({0, tabs.height, static_cast<float>(size.x), k}, {75, 110, 142, 135});
        sf::ConvexShape mark(8);
        for (int i = 0; i < 8; ++i) {
            const auto a = i * sim::constants::pi / 4;
            const float r = (i % 2 ? 4 : 16) * k;
            mark.setPoint(i, {r * static_cast<float>(std::cos(a)), r * static_cast<float>(std::sin(a))});
        }
        sf::CircleShape orbit(10 * k, 40);
        orbit.setPosition(24 * k, 17 * k);
        orbit.setOutlineColor(amber);
        orbit.setOutlineThickness(k);
        orbit.setFillColor(sf::Color::Transparent);
        window.draw(orbit);
        mark.setPosition(34 * k, 27 * k);
        mark.setFillColor(amber);
        window.draw(mark);
        draw_text("N E X U S", 61 * k, 13 * k, 21 * k, ink);
        group(tabs, std::array{"Полёт", "Наблюдение", "Стратегия"},
            observer_mode == ObserverMode::Off ? 0 : observer_mode == ObserverMode::Sandbox ? 1 : 2, 16 * k);
        label({size.x - 332 * k, 0, 95 * k, tabs.height}, clock_text(simulation_state.tick()), 16 * k, ink);
        const auto speed = time_warp_values[time_warp_index];
        const std::array<std::string, 5> buttons{"", "−",
            "×" + fixed(speed, speed < 1 ? 2 : 0), "+", "F10"};
        for (unsigned i = 0; i < buttons.size(); ++i) {
            const auto rect = time_button(size.x, k, i);
            box(rect, rect.contains(mouse) ? sf::Color(47, 70, 93) : sf::Color(19, 32, 49));
            if (i == 0) {
                const auto x = rect.left + rect.width * .5f;
                const auto y = rect.top + rect.height * .5f;
                if (paused) {
                    sf::ConvexShape play(3);
                    play.setPoint(0, {x - 5 * k, y - 7 * k});
                    play.setPoint(1, {x + 7 * k, y});
                    play.setPoint(2, {x - 5 * k, y + 7 * k});
                    play.setFillColor(amber);
                    window.draw(play);
                } else {
                    for (int j : {-1, 1}) box({x + (4 * j - 1.5f) * k, y - 7 * k, 3 * k, 14 * k}, amber);
                }
                continue;
            }
            label(rect, buttons[i], (i == 4 ? 13 : 16) * k, i == 2 ? amber : ink);
        }
        if (const auto bar = scale_bar(); bar.width > 0) {
            box(bar, {8, 18, 33, 229});
            const auto* station = observed_object ? simulation_state.find_station(*observed_object) : nullptr;
            const auto* ship = observed_object ? simulation_state.find_spacecraft(*observed_object) : nullptr;
            const auto system_id = station ? station->current_system_id : ship ? ship->current_system_id :
                observer_mode == ObserverMode::Strategy && strategy.inspected_system ?
                    *strategy.inspected_system : camera.viewed_system_id;
            const auto* system = simulation_state.map_system(system_id);
            const auto* galaxy = simulation_state.map_galaxy_for_system(system_id);
            const bool transit = ship ? ship->warp_drive.execution.state == sim::WarpState::Transit :
                observer_mode == ObserverMode::Off && simulation_state.active_spacecraft().warp_drive.execution.state == sim::WarpState::Transit;
            group(bar, std::array<std::string, 6>{"Вселенная", galaxy ? galaxy->name : "Галактика",
                system ? system->name : "Система", "Планета", "Орбита",
                station ? "Станция" : transit ? "Варп" : "Борт"}, requested_scale >= 0 ? requested_scale : current_scale(),
                std::min(13 * k, bar.width / 40));
        }
    }
    if (weather_editor.open && observer_mode == ObserverMode::Strategy) {
        draw_storm_controls();
        return;
    }
    if (roster.open || observer_mode != ObserverMode::Strategy || size.y < 530 * scale || size.x < 760 * scale) return;
    draw_text("F9   Варп-штормы", 28 * scale, 60 * scale, 14 * scale, {190, 166, 255});
    if (strategic_map_level == StrategicMapLevel::Galaxy) {
        draw_text(strategic_galaxy() ? strategic_galaxy()->name + "   /   Порты" : "Порты", 28 * scale, 80 * scale, 16 * scale, ink);
        const auto key = [&](float y, const std::string& text, sf::Color color) {
            sf::CircleShape dot(4 * scale);
            dot.setPosition(28 * scale, (y + 6) * scale);
            dot.setFillColor(color);
            window.draw(dot);
            draw_text(text, 44 * scale, y * scale, 15 * scale, color);
        };
        key(108, "Есть спрос", amber);
        key(132, "Спрос покрыт", sf::Color(125, 212, 196));
        draw_text("Shift + клик   Откуда", 28 * scale, 172 * scale, 15 * scale, muted);
        draw_text("Ctrl + клик     Куда", 28 * scale, 196 * scale, 15 * scale, muted);
        draw_text("ЛКМ   Выбрать систему", 28 * scale, 230 * scale, 15 * scale, muted);
        draw_text("B   Вселенная", 28 * scale, 258 * scale, 15 * scale, muted);
        draw_text("Ворота в другую галактику", 28 * scale, 300 * scale, 14 * scale, {171, 158, 255});
    } else if (strategic_map_level == StrategicMapLevel::Universe) {
        draw_text("ЛКМ   Открыть галактику", 28 * scale, 80 * scale, 16 * scale, ink);
    } else {
        draw_text("V   К галактике", 28 * scale, 80 * scale, 16 * scale, ink);
    }
    const auto& stats = game.stats();
    const float y = strategy_panel_bounds().top - 51 * scale;
    const float x = 28 * scale;
    sf::RectangleShape strip({size.x - 2 * x, 40 * scale});
    strip.setPosition(x, y);
    strip.setFillColor(sf::Color(10, 21, 37, 232));
    const auto bar = scale_bar();
    if (bar.width > 0) strip.setSize({bar.left - x, strip.getSize().y});
    window.draw(strip);
    if (bar.width > 0) {
        strip.setPosition(bar.left + bar.width, y);
        window.draw(strip);
    }
    const std::array<std::string, 4> facts{
        "Разведок  " + std::to_string(stats.surveyed),
        "Добыто  " + std::to_string(stats.mined),
        "В работе  " + std::to_string(stats.active_orders),
        "Доставок  " + std::to_string(stats.delivered)
    };
    const float space = (size.x - 2 * x - bar.width) * .25f;
    for (unsigned i = 0; i < facts.size(); ++i)
        draw_text(facts[i], x + 8 * scale + i * space + (i >= 2 ? bar.width : 0),
            y + 10 * scale, std::min(15 * scale, space * .09f), ink);
}
