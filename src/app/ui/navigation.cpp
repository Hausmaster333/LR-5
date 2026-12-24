#include "app/application.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace {
const sf::Color paper(238, 233, 218);
const sf::Color muted(165, 171, 164);
const sf::Color amber(230, 172, 102);

sf::String fold(sf::String name) {
    for (std::size_t i = 0; i < name.getSize(); ++i) {
        auto& code = name[i];
        if ((code >= 'A' && code <= 'Z') || (code >= 0x410 && code <= 0x42f)) code += 32;
        if (code == 0x401) code = 0x451;
    }
    return name;
}

std::string as_utf8(const sf::String& value) {
    const auto bytes = value.toUtf8();
    return {bytes.begin(), bytes.end()};
}
}

std::vector<Application::NavigationMatch> Application::navigation_matches() const {
    std::vector<NavigationMatch> result;
    const auto* system = strategic_system();
    if (!system) return result;
    const auto query = fold(navigation_query);
    const auto matches = [&](const std::string& name) {
        return !query.getSize() || fold(utf8(name)).find(query) != sf::String::InvalidPos;
    };
    for (const auto& station : simulation_state.stations()) {
        if (station.current_system_id != system->id || !matches(station.name)) continue;
        const auto anchor = std::min_element(system->navigation_beacons.begin(), system->navigation_beacons.end(),
            [&](const auto& a, const auto& b) {
                return (a.body.position - station.body.position).length_squared() <
                    (b.body.position - station.body.position).length_squared();
            });
        if (anchor != system->navigation_beacons.end())
            result.push_back({anchor->id, "Станция · " + station.name, station.id});
        if (result.size() == 5) return result;
    }
    for (const auto& beacon : system->navigation_beacons) {
        if (!matches(beacon.name)) continue;
        result.push_back({beacon.id, "Маяк · " + beacon.name, std::nullopt});
        if (result.size() == 5) break;
    }
    return result;
}

void Application::select_navigation_match(const NavigationMatch& match) {
    preview_beacon(match.beacon, false);
    navigation_focus_station = match.station;
}

void Application::preview_beacon(std::uint32_t beacon, bool free_warp) {
    const bool keep_previous = navigation_previous_route && navigation_focus_beacon == beacon;
    navigation_focus_beacon = beacon;
    navigation_focus_station.reset();
    const auto result = free_warp
        ? simulation_state.preview_hybrid_warp(beacon, {{100'000, 5000, 100}, {20, 5, 2000}})
        : simulation_state.preview_warp_routes_to_beacon(beacon, sim::RouteCostMode::Balanced);
    if (!result.success || result.routes.empty()) {
        if (route_preview_active() && pending_target_beacon == beacon)
            navigation_previous_route = pending_routes[selected_pending_route];
        else if (pending_target_beacon != beacon) navigation_previous_route.reset();
        navigation_refusal = result.error;
        clear_route_preview();
        show_status(result.error);
        return;
    }
    navigation_refusal.clear();
    if (!keep_previous) navigation_previous_route.reset();
    pending_routes = result.routes;
    pending_target_beacon = beacon;
    selected_pending_route = 0;
    show_status("Маршрут рассчитан");
}

void Application::fit_navigation_route() {
    if (strategic_map_level != StrategicMapLevel::StarSystem || !strategic_system()) return;
    const sim::Route* route = route_preview_active() ? &pending_routes[selected_pending_route]
        : navigation_previous_route ? &*navigation_previous_route : simulation_state.active_route();
    if (!route) return;
    std::optional<sim::Vec2> low;
    sim::Vec2 high;
    for (auto id : route->beacon_ids) {
        const auto* beacon = simulation_state.find_beacon(id);
        if (!beacon || simulation_state.find_star_system_for_beacon(id) != strategic_system()) continue;
        const auto pos = beacon->body.position;
        if (!low) {
            low = pos;
            high = pos;
        } else {
            low->x = std::min(low->x, pos.x);
            low->y = std::min(low->y, pos.y);
            high.x = std::max(high.x, pos.x);
            high.y = std::max(high.y, pos.y);
        }
    }
    if (!low || (high - *low).length_squared() <= 1.0) return;
    const auto size = window.getSize();
    const double horizontal = size.x * 0.56 / std::max(1.0, high.x - low->x);
    const double vertical = size.y * 0.51 / std::max(1.0, high.y - low->y);
    zoom = std::clamp(std::min(horizontal, vertical), minimum_zoom, maximum_zoom);
    camera.position = (*low + high) * 0.5;
}

bool Application::handle_navigation_key(sf::Keyboard::Key key) {
    if (!strategic_map_visible()) return false;
    if (key == sf::Keyboard::Escape && navigation_search_open) {
        navigation_search_open = false;
        return true;
    }
    if (key == sf::Keyboard::Escape && !route_preview_active() && navigation_focus_beacon) {
        navigation_focus_beacon.reset();
        navigation_focus_station.reset();
        navigation_previous_route.reset();
        navigation_refusal.clear();
        return true;
    }
    if (key == sf::Keyboard::F2 && strategic_map_level == StrategicMapLevel::StarSystem) {
        navigation_search_open = !navigation_search_open;
        navigation_query.clear();
        return true;
    }
    if (navigation_search_open) {
        if (key == sf::Keyboard::Enter) {
            const auto found = navigation_matches();
            if (!found.empty()) {
                navigation_search_open = false;
                select_navigation_match(found.front());
            }
        }
        return true;
    }
    if (key == sf::Keyboard::G) {
        fit_navigation_route();
        return true;
    }
    if (key == sf::Keyboard::F3) {
        navigation_faction_layer = !navigation_faction_layer;
        return true;
    }
    if (key == sf::Keyboard::F4) {
        navigation_links_layer = !navigation_links_layer;
        return true;
    }
    if (key == sf::Keyboard::F5 && navigation_focus_beacon) {
        select_navigation_match({*navigation_focus_beacon, {}, navigation_focus_station});
        return true;
    }
    return false;
}

bool Application::handle_navigation_text(sf::Uint32 value) {
    if (!navigation_search_open || !strategic_map_visible()) return false;
    if (value == 8 && navigation_query.getSize()) navigation_query.erase(navigation_query.getSize() - 1);
    else if (value >= 32 && value != 127 && navigation_query.getSize() < 40) navigation_query += value;
    return true;
}

bool Application::handle_navigation_click(sf::Vector2i mouse) {
    if (!navigation_search_open || !strategic_map_visible()) return false;
    const float scale = ui_scale();
    const auto matches = navigation_matches();
    const auto top = 118.0f * scale;
    if (mouse.x >= 30.0f * scale && mouse.x < 422.0f * scale && mouse.y >= top) {
        const auto index = static_cast<std::size_t>((mouse.y - top) / (30.0f * scale));
        if (index < matches.size()) {
            navigation_search_open = false;
            select_navigation_match(matches[index]);
        }
    }
    return true;
}

void Application::draw_route_focus() {
    const auto size = window.getSize();
    const bool local = strategic_map_level == StrategicMapLevel::StarSystem;
    const auto project = [&](std::uint32_t beacon) -> std::optional<sf::Vector2f> {
        const auto* entry = simulation_state.find_beacon(beacon);
        const auto* system = simulation_state.find_star_system_for_beacon(beacon);
        if (!entry || !system) return {};
        if (local) {
            if (system != strategic_system()) return {};
            return world_to_screen(entry->body.position);
        }
        const auto* galaxy = simulation_state.map_galaxy_for_beacon(beacon);
        if (!galaxy) return {};
        if (strategic_map_level == StrategicMapLevel::Universe)
            return interstellar_to_screen(galaxy->universe_position_ly);
        if (galaxy != strategic_galaxy()) return {};
        return interstellar_to_screen(system->interstellar_position_ly);
    };
    const auto draw = [&](const sim::Route& route, sf::Color color, bool dashed) {
        for (std::size_t i = 1; i < route.beacon_ids.size(); ++i) {
            const auto a = project(route.beacon_ids[i - 1]);
            const auto b = project(route.beacon_ids[i]);
            if (!a || !b) continue;
            const auto delta = *b - *a;
            const auto length = std::hypot(delta.x, delta.y);
            if (!std::isfinite(length) || length < 1.0f) continue;
            const sf::FloatRect viewport(-160, -160, size.x + 320.0f, size.y + 320.0f);
            if (!viewport.contains(*a) && !viewport.contains(*b)) continue;
            const bool segmented = dashed || route.implicit_at(i - 1);
            if (segmented) {
                const auto steps = std::clamp(static_cast<int>(std::min(length / 10.0f, 220.0f)), 1, 220);
                for (int j = 0; j < steps; j += 2) {
                    const sf::Vertex piece[]{{*a + delta * (static_cast<float>(j) / steps), color},
                        {*a + delta * (static_cast<float>(j + 1) / steps), color}};
                    window.draw(piece, 2, sf::Lines);
                }
            } else {
                const sf::Vector2f normal(-delta.y / length, delta.x / length);
                const sf::Vertex stroke[]{{*a - normal, color}, {*a + normal, color},
                    {*b - normal, color}, {*b + normal, color}};
                window.draw(stroke, 4, sf::TriangleStrip);
            }
            if (i - 1 >= route.legs.size() || route.implicit_at(i - 1)) continue;
            const auto* edge = simulation_state.route_graph().find_edge(route.legs[i - 1].edge);
            if (!edge) continue;
            const auto ship = simulation_state.active_spacecraft_id_value();
            const bool denied = !simulation_state.edge_access_for_ship(ship, *edge);
            if (!simulation_state.passage_open(*edge) || denied) {
                const auto mid = (*a + *b) * 0.5f;
                draw_text(denied ? "× Нет допуска" : "× Закрыто", mid.x + 8, mid.y - 24, 15 * ui_scale(), amber);
            }
        }
    };
    if (navigation_previous_route) draw(*navigation_previous_route, muted, true);
    if (route_preview_active()) {
        for (std::size_t i = 0; i < pending_routes.size(); ++i)
            if (i != selected_pending_route) draw(pending_routes[i], sf::Color(109, 114, 108, 160), true);
        draw(pending_routes[selected_pending_route], paper, false);
    } else if (const auto* active = simulation_state.active_route()) draw(*active, paper, false);
}

void Application::draw_navigation_ui() {
    const auto size = window.getSize();
    const float scale = ui_scale();
    const auto plate = [&](float x, float y, float w, float h) {
        sf::RectangleShape matte({std::max(0.0f, w), h});
        matte.setPosition(x, y);
        matte.setFillColor(sf::Color(21, 24, 23, 237));
        window.draw(matte);
    };
    const auto* system = strategic_system();
    const auto* galaxy = strategic_galaxy();
    const std::string scope = strategic_map_level == StrategicMapLevel::Universe ? "Вселенная"
        : strategic_map_level == StrategicMapLevel::Galaxy && galaxy ? galaxy->name
        : system ? system->name : "Карта";
    plate(14 * scale, 14 * scale, size.x - 28 * scale, 52 * scale);
    draw_text("NEXUS  /  Маршруты", 28 * scale, 21 * scale, 19 * scale, paper);
    draw_text(scope + (paused ? "  /  Пауза" : "  /  ×" + fixed(time_warp_values[time_warp_index], 2)),
        28 * scale, 42 * scale, 13 * scale, muted);
    if (size.x > 750 * scale)
        draw_text("V Полёт · G На путь · F2 Поиск · F3 Фракции · F4 Связи",
            size.x - 475 * scale, 28 * scale, 14 * scale, muted);
    if (navigation_search_open) {
        const auto found = navigation_matches();
        plate(28 * scale, 78 * scale, 400 * scale, (49 + 30 * std::max<std::size_t>(1, found.size())) * scale);
        draw_text("Поиск: " + as_utf8(navigation_query) + "│", 40 * scale, 88 * scale, 16 * scale, paper);
        if (found.empty()) draw_text("Станции и маяки не найдены", 40 * scale, 121 * scale, 15 * scale, muted);
        for (std::size_t i = 0; i < found.size(); ++i)
            draw_text(found[i].label, 40 * scale, (121 + 30 * i) * scale, 15 * scale, i == 0 ? paper : muted);
    }
    if (navigation_faction_layer && !navigation_search_open) {
        plate(14 * scale, 73 * scale, 348 * scale, 61 * scale);
        draw_text("Доступ · активный корабль", 26 * scale, 78 * scale, 18 * scale, paper);
        draw_text("× Запрет / закрытие  ·  влияние отдельно", 26 * scale, 104 * scale, 13 * scale, muted);
    }
    if (navigation_focus_station && !navigation_search_open) {
        if (const auto* station = simulation_state.find_station(*navigation_focus_station)) {
            const auto top = (navigation_faction_layer ? 246.0f : 73.0f) * scale;
            plate(14 * scale, top, 356 * scale, 77 * scale);
            const bool allowed = simulation_state.station_access_for_ship(
                simulation_state.active_spacecraft_id_value(), station->id);
            draw_text(station->name, 26 * scale, top + 4 * scale, 17 * scale, paper);
            draw_text(allowed ? "Станция: допуск есть" : "Станция: нет допуска",
                26 * scale, top + 28 * scale, 15 * scale, allowed ? muted : amber);
            draw_text("Маршрут — до ближайшего маяка", 26 * scale, top + 50 * scale, 13 * scale, muted);
        }
    }
    if (navigation_faction_layer && navigation_focus_beacon && !navigation_search_open) {
        const auto* node = simulation_state.route_graph().find_node_by_beacon(*navigation_focus_beacon);
        const auto* system_at = simulation_state.find_star_system_for_beacon(*navigation_focus_beacon);
        const auto controller = system_at ? simulation_state.system_controller(system_at->id) : std::nullopt;
        const auto& graph = simulation_state.route_graph();
        const sim::RouteEdge* selected = nullptr;
        const auto inspect = [&](const sim::Route& route) {
            if (!route.legs.empty() && !route.implicit_at(route.legs.size() - 1))
                selected = graph.find_edge(route.legs.back().edge);
        };
        if (navigation_previous_route) inspect(*navigation_previous_route);
        else if (route_preview_active()) inspect(pending_routes[selected_pending_route]);
        if (!selected && node) for (const auto& edge : graph.edges()) {
            if (edge.to_node_id == node->id && (!selected || edge.departure_gate_id)) selected = &edge;
            if (selected && selected->departure_gate_id) break;
        }
        const auto top = 144 * scale;
        plate(14 * scale, top, 356 * scale, 91 * scale);
        draw_text(beacon_short_name(*navigation_focus_beacon), 26 * scale, top + 5 * scale, 17 * scale, paper);
        if (selected) {
            const auto actor = simulation_state.active_spacecraft_id_value();
            const auto owner = simulation_state.gate_owner(selected->arrival_gate_id);
            const bool allowed = simulation_state.edge_access_for_ship(actor, *selected);
            const bool open = simulation_state.passage_open(*selected);
            draw_text(!open ? "Закрыт для всех" : allowed ? "Допуск есть" : "Нет допуска",
                26 * scale, top + 30 * scale, 16 * scale, allowed && open ? paper : amber);
            const auto name = [](std::optional<factions::FactionId> id) {
                return id ? "№" + std::to_string(*id) : std::string("не указан");
            };
            draw_text("Владелец " + name(owner) + "   /   Контроль " + name(controller),
                26 * scale, top + 56 * scale, 13 * scale, muted);
        } else {
            draw_text("Допуск не определён", 26 * scale, top + 30 * scale, 15 * scale, amber);
        }
    }
    if (!navigation_refusal.empty()) {
        const float y = route_preview_active() ? route_preview_panel_bounds().top - 59 * scale
            : size.y - 77 * scale;
        plate(14 * scale, y, size.x - 28 * scale, 48 * scale);
        draw_text(navigation_refusal, 28 * scale, y + 3 * scale, 17 * scale, amber);
        draw_text("F5 · пересчитать    Esc · закрыть", 28 * scale, y + 25 * scale, 13 * scale, muted);
    } else if (!route_preview_active() && !navigation_search_open) {
        const float y = size.y - 54 * scale;
        plate(14 * scale, y, size.x - 28 * scale, 36 * scale);
        draw_text(status_timer > 0.0 ? status_message : "Выберите маяк. Shift + клик — свободный варп.",
            28 * scale, y + 6 * scale, 15 * scale, muted);
    }
}
