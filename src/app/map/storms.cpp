#include "app/application.hpp"

#include <algorithm>
#include <cmath>

bool Application::storm_key(sf::Keyboard::Key key) {
    auto& editor = weather_editor;
    if (key == sf::Keyboard::F9) {
        editor.open = !editor.open;
        strategy.confirming = false;
        if (editor.open && strategic_map_level == StrategicMapLevel::StarSystem)
            open_strategy_map(strategic_galaxy_id);
        return true;
    }
    if (!editor.open || key == sf::Keyboard::Home) return false;
    switch (key) {
        case sf::Keyboard::Escape: editor.open = false; break;
        case sf::Keyboard::B:
            if (strategic_map_level == StrategicMapLevel::Universe) open_strategy_map(strategic_galaxy_id);
            else open_universe_map();
            break;
        case sf::Keyboard::LBracket: editor.radius = std::max(3, editor.radius - 3); break;
        case sf::Keyboard::RBracket: editor.radius = std::min(120, editor.radius + 3); break;
        case sf::Keyboard::Up: editor.peak = std::min(100, editor.peak + 5); break;
        case sf::Keyboard::Down: editor.peak = std::max(5, editor.peak - 5); break;
        case sf::Keyboard::Left: editor.duration = std::max(15, editor.duration - 15); break;
        case sf::Keyboard::Right: editor.duration = std::min(600, editor.duration + 15); break;
        case sf::Keyboard::T: editor.sudden = !editor.sudden; break;
        case sf::Keyboard::M: editor.moving = !editor.moving; break;
        case sf::Keyboard::Delete:
            while (!editor.created.empty()) {
                const auto id = editor.created.back();
                editor.created.pop_back();
                if (simulation_state.remove_storm(id)) break;
            }
            break;
        default: break;
    }
    return true;
}

void Application::place_storm(sf::Vector2i mouse) {
    auto& editor = weather_editor;
    const auto scale = std::min(ui_scale(), window.getSize().x / 960.f);
    if (mouse.y < 64 * scale || mouse.y > window.getSize().y - 104 * scale) return;
    sim::WarpStorm storm;
    storm.predictable = !editor.sudden;
    storm.start = simulation_state.tick() + (storm.predictable ? 10 : 0) * travel::ticks_per_second;
    storm.peak = editor.peak / 100.;
    storm.duration = editor.duration * travel::ticks_per_second;
    if (strategic_map_level == StrategicMapLevel::Universe) {
        float nearest = 22 * ui_scale();
        for (const auto& [point, edge] : editor.corridors) {
            const auto v = point - sf::Vector2f(mouse);
            const auto distance = std::hypot(v.x, v.y);
            if (distance < nearest) {
                nearest = distance;
                storm.corridor = edge;
            }
        }
        if (!storm.corridor) return;
    } else if (strategic_map_level == StrategicMapLevel::Galaxy && strategic_galaxy()) {
        storm.galaxy = strategic_galaxy()->id;
        storm.origin = screen_to_interstellar(mouse);
        storm.radius = editor.radius;
        if (editor.moving) storm.velocity = sim::Vec2{1.2, -.6} * (storm.radius / editor.duration);
    } else return;
    std::erase_if(editor.created, [&](auto id) { return !simulation_state.storm_by_id(id); });
    editor.created.push_back(simulation_state.add_storm(storm));
}

void Application::draw_storm_controls() {
    const auto& editor = weather_editor;
    const auto size = window.getSize();
    const float scale = std::min(ui_scale(), size.x / 960.f);
    const auto universal = strategic_map_level == StrategicMapLevel::Universe;
    const sf::Color lilac(202, 177, 255), ink(230, 235, 248), dim(164, 182, 207);
    if (!universal && strategic_map_level == StrategicMapLevel::Galaxy) {
        const auto cursor = sf::Mouse::getPosition(window);
        if (cursor.y > 64 * scale && cursor.y < size.y - 104 * scale && window.hasFocus())
            draw_front(sf::Vector2f(cursor), float(camera.zoom * editor.radius), 0, true);
    }
    const float y = size.y - 102 * scale;
    draw_panel(18 * scale, y, size.x - 36 * scale, 86 * scale, {11, 16, 32, 245});
    const auto label = [&](float x, float row, const std::string& value, sf::Color color) {
        draw_text(value, x * scale, y + row * scale, 15 * scale, color);
    };
    label(34, 8, "F9   Варп-штормы   /   Эксперимент", lilac);
    label(336, 8, universal ? "ЛКМ по центру коридора" : "ЛКМ   Разместить фронт", ink);
    label(600, 8, "B   Сменить масштаб", dim);
    label(793, 8, "Del   Отменить", dim);
    label(34, 34, "↑ ↓   Пик   " + std::to_string(editor.peak) + "%", ink);
    label(205, 34, "← →   Срок   " + std::to_string(editor.duration) + " с", ink);
    label(404, 34, editor.sudden ? "T   Сразу на пике" : "T   Прогноз за 10 с", ink);
    if (!universal) {
        label(600, 34, "[ ]   Радиус   " + std::to_string(editor.radius) + " св. л.", ink);
        label(793, 34, editor.moving ? "M   Дрейф" : "M   На месте", ink);
    }
    label(34, 58, "Явлений   " + std::to_string(simulation_state.storms().size()), dim);
    label(205, 58, paused ? "P   Продолжить" : "P   Пауза", dim);
    label(404, 58, "Пунктир   Прогноз", lilac);
    label(600, 58, "Помехи", {246, 180, 90});
    label(793, 58, "Вход закрыт", {255, 120, 139});
}

void Application::draw_front(sf::Vector2f center, float radius, double strength, bool warning) {
    if (radius < 1.f || !std::isfinite(radius)) return;
    const auto size = window.getSize();
    if (center.x + radius < 0 || center.y + radius < 0 ||
        center.x - radius > size.x || center.y - radius > size.y) return;
    const float time = float(simulation_state.tick() % (600 * travel::ticks_per_second)) / travel::ticks_per_second;
    const auto power = static_cast<float>(strength);
    if (!warning && power > 0) draw_sky_layer(SkyLayer::Storm, center, radius, 0, power);
    const sf::Color violet(172, 100, 255, 165);
    sf::VertexArray curves(sf::Lines);
    sf::VertexArray mist(sf::TriangleFan);
    mist.append({center, {static_cast<sf::Uint8>(139 + 98 * power), 50, 223, static_cast<sf::Uint8>((sky_ready ? 65 : 153) * power)}});
    const int layers = power > 0 ? 13 : 1;
    for (int j = 0; j < layers; ++j) {
        const auto color = j == 0 ? violet : sf::Color(185, 118, 255, static_cast<sf::Uint8>(power * (30 + j * 5)));
        sf::Vector2f previous;
        for (int i = 0; i <= 96; ++i) {
            const float a = i * 6.2831853f / 96;
            const float r = j == 0 ? radius : radius * (.94f - .052f * j) *
                (1.f + .063f * std::sin(a * 5.f + j * .36f + time * .6f) + .032f * std::cos(a * 11.f - time));
            const auto p = center + sf::Vector2f(std::cos(a), std::sin(a)) * r;
            if (j == 0) mist.append({p, {98, 68, 238, 0}});
            if (i && (j || !warning || i % 4 < 2)) {
                curves.append({previous, color});
                curves.append({p, color});
            }
            previous = p;
        }
    }
    if (power > 0) window.draw(mist, sf::BlendAdd);
    if (power >= .8f) {
        const float core = radius * (1.f - .8f / (1.5f * power));
        for (float x = -core; x < core; x += std::max(6.f, core / 40)) {
            const float h = std::sqrt(std::max(0.f, core * core - x * x));
            const sf::Color hot(255, 112, 149, 140);
            curves.append({center + sf::Vector2f(x + h, x - h) * .7071f, hot});
            curves.append({center + sf::Vector2f(x - h, x + h) * .7071f, hot});
        }
    }
    window.draw(curves, sf::BlendAdd);
}
