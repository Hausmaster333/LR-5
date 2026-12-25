#include "app/application.hpp"

#include <algorithm>
#include <array>
#include <string>

void Application::blend_charts() {
    const auto size = window.getSize();
    if (!size.x || !size.y) return;
    if (chart_frame.getSize() != size) {
        chart_ready = false;
        chart_fade_until = 0;
    }
    // Снимок содержит только мир. Подписи интерфейса остаются резкими во время перехода.
    if (chart_ready && visual_time < chart_fade_until) {
        const double t = std::clamp((chart_fade_until - visual_time) / 0.22, 0.0, 1.0);
        sf::Sprite previous(chart_frame);
        previous.setColor({255, 255, 255, static_cast<sf::Uint8>(255 * t * t * (3 - 2 * t))});
        window.draw(previous);
    } else if (camera.zoom_remaining != 0) {
        if (chart_frame.getSize() != size && !chart_frame.create(size.x, size.y)) return;
        chart_frame.update(window);
        chart_ready = true;
    } else {
        chart_ready = false;
    }
}

sf::FloatRect Application::session_tabs() const {
    const auto width = window.getSize().x;
    const auto scale = ui_scale();
    if (width < 1100 * scale || diagnostics_visible || help_visible ||
        (observer_mode == ObserverMode::Off && strategic_map_visible())) return {};
    const float span = 3 * 144 * scale;
    return {(width - span) / 2, 10 * scale, span, 45 * scale};
}

void Application::draw_session_bar() {
    const auto size = window.getSize();
    const float scale = ui_scale();
    const auto ink = sf::Color(235, 231, 217);
    const auto amber = sf::Color(237, 177, 101);
    const auto muted = sf::Color(175, 181, 176);
    if (const auto tabs = session_tabs(); tabs.width > 0) {
        const std::array<std::string, 3> labels{"Home  Полёт", "F6  Наблюдение", "F7  Стратегия"};
        const auto selected = observer_mode == ObserverMode::Off ? 0U :
            observer_mode == ObserverMode::Sandbox ? 1U : 2U;
        for (unsigned i = 0; i < labels.size(); ++i) {
            const float x = tabs.left + i * tabs.width / labels.size();
            draw_text(labels[i], x, 22 * scale, 16 * scale, i == selected ? amber : muted);
            if (i == selected) {
                sf::RectangleShape rule({110 * scale, 2 * scale});
                rule.setPosition(x, 54 * scale);
                rule.setFillColor(amber);
                window.draw(rule);
            }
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
    strip.setFillColor(sf::Color(19, 23, 24, 232));
    window.draw(strip);
    const auto seconds = simulation_state.tick() / travel::ticks_per_second;
    const auto clock = paused ? "Пауза" : "×" + fixed(time_warp_values[time_warp_index], 1);
    const std::array<std::string, 5> facts{
        std::to_string(seconds) + " с   " + clock,
        "Разведок  " + std::to_string(stats.surveyed),
        "Добыто  " + std::to_string(stats.mined),
        "В работе  " + std::to_string(stats.active_orders),
        "Доставок  " + std::to_string(stats.delivered)
    };
    for (unsigned i = 0; i < facts.size(); ++i)
        draw_text(facts[i], x + 12 * scale + i * strip.getSize().x / facts.size(),
            y + 9 * scale, 15 * scale, i ? ink : amber);
}
