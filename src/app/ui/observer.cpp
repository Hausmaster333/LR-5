#include "sim/agents/agent_simulation.hpp"
#include "app/application.hpp"

#include <algorithm>
#include <cmath>

void Application::set_observer_mode(ObserverMode requested, std::optional<std::uint32_t> target) {
    cancel_focus();
    chart_ready = previous_transit = false;
    chart_fade_until = 0;
    detached = false;
    panels_hidden = false;
    if (observer_mode == ObserverMode::Sandbox && observed_object) focus_subject = observed_object;
    navigation.search_open = false;
    strategy.confirming = false;
    weather_editor.open = false;
    roster = {};
    flight_keys = {};
    diagnostics_visible = help_visible = false;
    observer_mode = requested;
    plan_offset.reset();
    observer_panel = agent_panel = {};
    observed_object.reset();
    if (requested == ObserverMode::Off) {
        return_to_ship();
        return;
    }
    if (requested == ObserverMode::Sandbox) observed_object = simulation_state.active_spacecraft_id_value();
    if (requested == ObserverMode::Sandbox && !target && focus_subject &&
        (simulation_state.find_spacecraft(*focus_subject) || simulation_state.find_station(*focus_subject))) {
        target = focus_subject;
    }
    if (requested == ObserverMode::Sandbox && !target) {
        for (auto it = game.civilians().trace().rbegin(); it != game.civilians().trace().rend(); ++it) {
            const auto id = it->state.ship;
            const auto* actor = simulation_state.find_spacecraft(id);
            if (id != *observed_object && actor && actor->alive() && !game.civilians().complete(id)) {
                observed_object = id;
                break;
            }
        }
    }
    if (requested == ObserverMode::Sandbox) {
        return_to_ship();
        camera.enter_free_mode();
        if (target) follow_object(*target);
        else update_observer_camera();
    } else {
        navigation.clear_preview();
        open_strategy_map();
        if (!selected_strategy_receipt()) {
            strategy.clear_selection();
        }
        refresh_strategy_draft();
        if (strategy.source) {
            if (const auto* system = simulation_state.map_system_for_beacon(game.civilians().depots().at(*strategy.source).beacon))
                strategy.inspected_system = system->id;
        }
    }
}

bool Application::handle_observer_key(sf::Keyboard::Key key) {
    if (key == sf::Keyboard::F6 || key == sf::Keyboard::F7) {
        const auto requested = key == sf::Keyboard::F6 ? ObserverMode::Sandbox : ObserverMode::Strategy;
        if (requested == ObserverMode::Sandbox && observer_mode == ObserverMode::Strategy) {
            auto target = strategy.ship;
            if (roster.open) {
                if (roster.refresh_at == 0) refresh_roster();
                if (roster.cursor >= roster.rows.size()) return true;
                target = roster.rows[roster.cursor].id;
            }
            set_observer_mode(requested, target);
        } else set_observer_mode(observer_mode == requested ? ObserverMode::Off : requested);
        return true;
    }
    if (observer_mode == ObserverMode::Off) return false;
    if (roster.open && key != sf::Keyboard::Home) {
        handle_roster_key(key);
        return true;
    }
    if (observer_mode == ObserverMode::Strategy && storm_key(key)) return true;
    if (key == sf::Keyboard::Escape || key == sf::Keyboard::Home) {
        if (observer_mode == ObserverMode::Strategy && strategy.confirming && key == sf::Keyboard::Escape) {
            strategy.confirming = false;
            return true;
        }
        set_observer_mode(ObserverMode::Off);
        return true;
    }
    if (observer_mode == ObserverMode::Strategy) {
        if (key == sf::Keyboard::B) {
            strategy.inspected_system.reset();
            open_universe_map();
            return true;
        }
        return handle_strategy_key(key);
    }
    if (key == sf::Keyboard::PageUp || key == sf::Keyboard::PageDown) {
        const auto first = plan_offset.value_or(0);
        plan_offset = key == sf::Keyboard::PageDown ? first + 1 : (first ? first - 1 : 0);
        return true;
    }
    if (key == sf::Keyboard::Tab) {
        dragging_camera = false;
        camera.zoom_remaining = 0;
        roster.open = true;
        refresh_roster();
    }
    return true; // Наблюдение не выдаёт игровых команд, включая Tab и F8.
}

bool Application::handle_observer_click(sf::Vector2i mouse) {
    if (observer_mode == ObserverMode::Off) return false;
    const auto point = sf::Vector2f(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
    if (observer_mode == ObserverMode::Strategy) {
        if (roster.open) {
            handle_roster_click(point);
            return true;
        }
        if (weather_editor.open) {
            place_storm(mouse);
            return true;
        }
        if (handle_strategy_click(point) || !strategic_map_visible()) return true;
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
            if (target) {
                strategy.inspected_system.reset();
                open_strategy_map(*target);
            }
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
            strategy.inspected_system = target;
            strategy.inspected_store.reset();
            if (target) {
                const bool source = sf::Keyboard::isKeyPressed(sf::Keyboard::LShift) ||
                    sf::Keyboard::isKeyPressed(sf::Keyboard::RShift);
                const bool destination = sf::Keyboard::isKeyPressed(sf::Keyboard::LControl) ||
                    sf::Keyboard::isKeyPressed(sf::Keyboard::RControl);
                if (source || destination) inspect_system_action(source ? 0 : 1);
            }
        } else if (const auto* system = strategic_system()) {
            for (const auto& label : beacon_labels) {
                if (!label.bounds.contains(point)) continue;
                const auto* station = simulation_state.find_station(label.station);
                if (station && station->current_system_id == system->id)
                    set_observer_mode(ObserverMode::Sandbox, station->id);
                break;
            }
        }
        return true;
    }
    if (roster.open) {
        handle_roster_click(point);
        return true;
    }
    if (!panels_hidden && (observer_panel.contains(point) || agent_panel.contains(point))) return true;
    if (strategic_map_visible()) return true;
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
    for (const auto& station : simulation_state.stations()) {
        if (station.current_system_id != camera.viewed_system_id) continue;
        const auto delta = world_to_screen(station.structural_origin()) - point;
        const float distance = delta.x * delta.x + delta.y * delta.y;
        if (distance < best) {
            best = distance;
            chosen = station.id;
        }
    }
    if (chosen) follow_object(*chosen);
    return true;
}

void Application::follow_object(std::uint32_t id) {
    const auto* station = simulation_state.find_station(id);
    const auto* ship = simulation_state.find_spacecraft(id);
    if (!station && (!ship || !ship->alive())) return;
    cancel_focus();
    chart_ready = previous_transit = false;
    chart_fade_until = 0;
    detached = false;
    if (strategic_map_visible()) {
        camera.enter_free_mode();
        camera.zoom = 1.;
    }
    if (station) {
        // В кадре остаётся и ближайшая зона манёвра, и сам причал.
        const auto extent = std::max({game.terminal_range(id), station->width, station->height, 1.});
        const auto size = window.getSize();
        camera.zoom = std::min(size.x * .16, size.y * .38) / extent;
    } else if (camera.zoom < .012 || (observed_object && simulation_state.find_station(*observed_object))) {
        camera.zoom = 1.;
    }
    roster = {};
    dragging_camera = false;
    camera.zoom_remaining = 0;
    plan_offset.reset();
    observed_object = id;
    update_observer_camera();
}

void Application::update_observer_camera() {
    if (observer_mode != ObserverMode::Sandbox || !observed_object) return;
    if (const auto* station = simulation_state.find_station(*observed_object)) {
        camera.position = station->structural_origin();
        camera.viewed_system_id = station->current_system_id;
        return;
    }
    const auto* ship = simulation_state.find_spacecraft(*observed_object);
    if (!ship || !ship->physically_present()) return;
    camera.position = ship->body.position;
    camera.viewed_system_id = ship->current_system_id;
}
