#include "sim/agents/agent_simulation.hpp"
#include "app/view_model.hpp"
#include "app/application.hpp"

#include <algorithm>
#include <array>
#include <iterator>
#include <cmath>
#include <string>
#include <vector>

namespace {

const sf::Color ink(238, 233, 218);
const sf::Color subdued(173, 175, 168);
const sf::Color amber(230, 172, 102);
const sf::Color rule_color(87, 89, 81);

} // namespace

bool Application::handle_observer_key(sf::Keyboard::Key key) {
    if (key == sf::Keyboard::F6 || key == sf::Keyboard::F7) {
        navigation_search_open = false;
        strategy_confirming = false;
        const auto requested = key == sf::Keyboard::F6 ? ObserverMode::Sandbox : ObserverMode::Strategy;
        if (observer_mode == requested) {
            observer_mode = ObserverMode::Off;
            observed_ship.reset();
            return_to_ship();
        } else {
            observer_mode = requested;
            observed_ship = simulation_state.active_spacecraft_id_value();
            if (game.frontier() && requested == ObserverMode::Sandbox) {
                for (auto it = game.agents()->trace().rbegin(); it != game.agents()->trace().rend(); ++it) {
                    const auto id = it->state.ship;
                    const auto* actor = simulation_state.find_spacecraft(id);
                    if (id != *observed_ship && actor && actor->alive() && !game.agents()->complete(id)) {
                        observed_ship = id;
                        break;
                    }
                }
            }
            if (requested == ObserverMode::Sandbox) {
                return_to_ship();
                camera.enter_free_mode();
                update_observer_camera();
            } else {
                clear_route_preview();
                open_strategy_map();
                if (game.frontier() && !selected_strategy_receipt()) {
                    strategy_ship.reset();
                    strategy_source.reset();
                    strategy_destination.reset();
                }
                refresh_strategy_draft();
            }
        }
        return true;
    }
    if (observer_mode == ObserverMode::Off) return false;
    if (key == sf::Keyboard::Escape || key == sf::Keyboard::Home) {
        if (observer_mode == ObserverMode::Strategy && strategy_confirming && key == sf::Keyboard::Escape) {
            strategy_confirming = false;
            return true;
        }
        strategy_confirming = false;
        observer_mode = ObserverMode::Off;
        observed_ship.reset();
        return_to_ship();
        return true;
    }
    if (observer_mode == ObserverMode::Strategy) {
        if (key == sf::Keyboard::B) {
            open_universe_map();
            return true;
        }
        return handle_strategy_key(key);
    }
    if (observer_mode == ObserverMode::Sandbox && (key == sf::Keyboard::Tab ||
        (game.frontier() && key == sf::Keyboard::J))) {
        std::optional<std::uint32_t> first;
        std::optional<std::uint32_t> next;
        for (const auto& ship : simulation_state.spacecrafts()) {
            if (!ship.alive()) continue;
            if (key == sf::Keyboard::J && (!game.agents()->inspect(ship.id) ||
                game.agents()->complete(ship.id))) continue;
            if (!first || ship.id < *first) first = ship.id;
            if ((!observed_ship || ship.id > *observed_ship) && (!next || ship.id < *next)) next = ship.id;
        }
        observed_ship = next ? next : first;
        update_observer_camera();
    }
    return true; // Наблюдение не выдаёт игровых команд, включая Tab и F8.
}

bool Application::handle_observer_click(sf::Vector2i mouse) {
    if (observer_mode == ObserverMode::Off) return false;
    const auto point = sf::Vector2f(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
    if (observer_mode == ObserverMode::Strategy) {
        if (handle_strategy_click(point)) return true;
        float closest = 28.0f * ui_scale();
        std::optional<std::uint32_t> target;
        if (strategic_map_level == StrategicMapLevel::Universe) {
            for (const auto& galaxy : simulation_state.atlas()) {
                const auto p = interstellar_to_screen(galaxy.universe_position_ly) - point;
                const float distance = std::hypot(p.x, p.y);
                if (distance < closest) {
                    closest = distance;
                    target = galaxy.id;
                }
            }
            if (target) open_galaxy_map(*target);
        } else if (strategic_map_level == StrategicMapLevel::Galaxy) {
            if (const auto* galaxy = strategic_galaxy()) {
                for (const auto& system : galaxy->star_systems) {
                    const auto p = interstellar_to_screen(system.interstellar_position_ly) - point;
                    const float distance = std::hypot(p.x, p.y);
                    if (distance < closest) {
                        closest = distance;
                        target = system.id;
                    }
                }
            }
            if (target) {
                const bool source = sf::Keyboard::isKeyPressed(sf::Keyboard::LShift) ||
                    sf::Keyboard::isKeyPressed(sf::Keyboard::RShift);
                const bool destination = sf::Keyboard::isKeyPressed(sf::Keyboard::LControl) ||
                    sf::Keyboard::isKeyPressed(sf::Keyboard::RControl);
                if (game.frontier() && (source || destination)) {
                    const auto* system = simulation_state.find_star_system(*target);
                    const auto* port = interstellar_beacon_for_system(*system);
                    if (!port || !game.agents()->depots().contains(port->id)) {
                        strategy_notice = "В системе нет доступного склада";
                    } else if (destination && strategy_source == port->id) {
                        strategy_notice = "Выберите другой склад назначения";
                    } else {
                        if (source) strategy_source = port->id;
                        else strategy_destination = port->id;
                        strategy_notice.clear();
                        refresh_strategy_draft();
                    }
                    strategy_confirming = false;
                } else open_system_map(*target);
            }
        }
        return true;
    }
    const auto view = window.getSize();
    const auto width = std::min(36.0f * ui_scale(), static_cast<float>(view.x) * 0.08f);
    const auto threshold = width * width;
    float best = threshold;
    std::optional<std::uint32_t> chosen;
    for (const auto& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(camera.viewed_system_id)) continue;
        const auto delta = world_to_screen(ship.body.position) - point;
        const float distance = delta.x * delta.x + delta.y * delta.y;
        if (distance < best || (distance == best && chosen && ship.id < *chosen)) {
            best = distance;
            chosen = ship.id;
        }
    }
    if (chosen) {
        observed_ship = chosen;
        update_observer_camera();
    }
    return true;
}

void Application::update_observer_camera() {
    if (observer_mode != ObserverMode::Sandbox || !observed_ship) return;
    const auto* ship = simulation_state.find_spacecraft(*observed_ship);
    if (!ship || !ship->physically_present()) return;
    camera.position = ship->body.position;
    camera.viewed_system_id = ship->current_system_id;
}

void Application::draw_observer_ui() {
    if (observer_mode == ObserverMode::Off || !font_loaded) return;
    const auto size = window.getSize();
    const float scale = std::min(ui_scale(), std::max(0.5f, size.x / 900.0f));
    const float left = 28.0f * scale;
    const float right = std::max(left, size.x - left);
    const auto line = [&](float x, float y, float end) {
        const sf::Vertex points[]{
            sf::Vertex({x, y}, rule_color),
            sf::Vertex({end, y}, rule_color)
        };
        window.draw(points, 2, sf::Lines);
    };
    const auto at = [&](const std::string& text, float x, float y, float pixels, sf::Color color) {
        draw_text(text, x, y * scale, pixels * scale, color);
    };
    const char* title = observer_mode == ObserverMode::Sandbox ? "Наблюдение" : "Стратегический обзор";
    at("NEXUS / " + std::string(title), left, 15, 21, ink);
    at(observer_mode == ObserverMode::Sandbox ? "Только просмотр  ·  Esc полёт" : "Esc  ·  полёт",
       std::max(left, right - 242.0f * scale), 20, 15, subdued);
    line(left, 56.0f * scale, right);
    if (observer_mode == ObserverMode::Strategy) {
        draw_strategy_orders();
        return;
    }

    const auto* target = observed_ship ? simulation_state.find_spacecraft(*observed_ship) : nullptr;
    if (!target || !target->alive()) {
        at("Нет наблюдаемого корабля  ·  Tab выбрать", left, 70, 19, subdued);
        return;
    }
    at("Борт " + std::to_string(target->id), left, 69, 25, ink);
    at(game.frontier() ? "Tab  Все борта  ·  J  За работой" : "Tab следующий  ·  клик по кораблю",
       left, 105, 15, subdued);

    const auto flight = app::warp_presentation(target->warp_drive, simulation_state.tick());
    if (flight.remote()) {
        const auto message = flight.waiting_exit()
            ? "Борт ожидает безопасного выхода"
            : "Транзит · " + fixed(100.0 * flight.progress, 0) + "%";
        at(message, left, 134, 19, amber);
    } else if (const auto* system = simulation_state.find_star_system(target->current_system_id)) {
        at(system->name, left, 132, 19, ink);
    }

    const float panel_width = std::min(340.0f * scale, (right - left) * 0.46f);
    if (panel_width < 130.0f * scale || size.y < 350.0f * scale) return;
    const float panel_x = right - panel_width;
    const auto snapshot = game.agents() ? game.agents()->inspection(target->id) : std::nullopt;
    sf::RectangleShape panel({panel_width, 224.0f * scale});
    panel.setPosition(panel_x, 66.0f * scale);
    panel.setFillColor(sf::Color(21, 24, 23, 240));
    window.draw(panel);
    const float inset = panel_x + 14.0f * scale;
    at("События борта", inset, 78, 18, ink);
    line(inset, 110.0f * scale, right - 14.0f * scale);
    if (!snapshot) {
        const bool pilot = target->id == simulation_state.active_spacecraft_id_value();
        at(pilot ? "Управление пилота" : "Нет активного плана", inset, 125, 15, subdued);
        return;
    }
    const auto role = snapshot->role == agents::Role::Cargo ? "Грузовой" : "Разведчик";
    at(role + std::string(snapshot->owner == agents::Controller::Player ? " · игрок" : " · агент"),
        inset, 122, 15, subdued);

    if (game.frontier() && size.x > 840 * scale) {
        const bool finished = game.agents()->complete(target->id);
        at(finished ? "Задание завершено" : snapshot->role == agents::Role::Cargo ?
            "Снабжение станции" : "Исследование системы", left, 185, 16, subdued);
        if (!finished) at(app::observed_action(*snapshot), left, 210, 18, ink);
        if (size.y > 580 * scale && !finished) {
            const auto plan = game.agents()->remaining_plan(target->id);
            if (!plan.empty()) {
                at("План действий", inset, 318, 17, ink);
                for (std::size_t i = 0; i < std::min<std::size_t>(plan.size(), 5); ++i)
                    at(std::to_string(i + 1) + "   " + app::action_label(plan[i]), inset, 350 + i * 27, 16,
                       i == 0 ? amber : subdued);
            }
        }
        const auto& route = target->warp_drive.execution.route;
        const auto next = target->warp_drive.execution.current_route_index + 1;
        if (next < route.beacon_ids.size()) {
            const auto* to = simulation_state.find_star_system_for_beacon(route.beacon_ids[next]);
            if (to) at("Назначение  /  " + to->name, left, 238, 16, subdued);
        }
    }

    std::string latest;
    unsigned shown = 0;
    for (auto it = game.agents()->trace().rbegin(); it != game.agents()->trace().rend() && shown < 4; ++it) {
        if (it->state.ship != target->id) continue;
        const auto message = app::observed_action(it->state);
        if (message == latest) continue;
        const auto seconds = it->tick / travel::ticks_per_second;
        at(std::to_string(seconds) + "с  " + message, inset, 150 + shown * 27, 15,
           it->state.refusal == sim::WarpIssue::None ? ink : amber);
        latest = message;
        ++shown;
    }
    if (shown == 0) at(app::observed_action(*snapshot), inset, 150, 15, ink);
}
