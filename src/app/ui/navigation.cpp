#include "app/application.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace {
const sf::Color paper(238, 233, 218);
const sf::Color muted(159, 184, 209);
const sf::Color amber(230, 172, 102);
}

std::vector<app::NavigationMatch> app::NavigationState::matches(
        const sim::Simulation& world, const sim::WorldSystem* system) const {
    std::vector<NavigationMatch> result;
    if (!system) return result;
    const auto needle = fold(query);
    const auto accepts = [&](const std::string& name) {
        return !needle.getSize() || fold(sf::String::fromUtf8(name.begin(), name.end())).find(needle) != sf::String::InvalidPos;
    };
    for (const auto& station : world.stations()) {
        if (station.current_system_id != system->id || !accepts(station.name)) continue;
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
        if (!accepts(beacon.name)) continue;
        result.push_back({beacon.id, "Маяк · " + beacon.name, std::nullopt});
        if (result.size() == 5) break;
    }
    return result;
}

void Application::select_navigation_match(const app::NavigationMatch& match) {
    preview_beacon(match.beacon, false);
    navigation.focus_station = match.station;
}

void Application::preview_beacon(std::uint32_t beacon, bool free_warp) {
    const bool keep_previous = navigation.previous_route && navigation.focus_beacon == beacon;
    navigation.focus_beacon = beacon;
    navigation.focus_station.reset();
    const auto result = free_warp
        ? simulation_state.preview_hybrid_warp(beacon, {{100'000, 5000, 100}, {20, 5, 2000}})
        : simulation_state.preview_warp_routes_to_beacon(beacon, sim::RouteCostMode::Balanced);
    if (!result.success || result.routes.empty()) {
        if (navigation.has_preview() && navigation.destination == beacon)
            navigation.previous_route = navigation.routes[navigation.selected];
        else if (navigation.destination != beacon) navigation.previous_route.reset();
        navigation.refusal = result.error;
        navigation.clear_preview();
        show_status(result.error);
        return;
    }
    navigation.refusal.clear();
    if (!keep_previous) navigation.previous_route.reset();
    navigation.routes = result.routes;
    navigation.destination = beacon;
    navigation.selected = 0;
    show_status("Маршрут рассчитан");
}

void Application::fit_navigation_route() {
    if (strategic_map_level != StrategicMapLevel::StarSystem || !strategic_system()) return;
    const sim::Route* route = navigation.has_preview() ? &navigation.routes[navigation.selected]
        : navigation.previous_route ? &*navigation.previous_route : simulation_state.active_route();
    if (!route) return;
    std::optional<sim::Vec2> low;
    sim::Vec2 high;
    for (auto id : route->beacon_ids) {
        if (simulation_state.map_system_for_beacon(id) != strategic_system()) continue;
        const auto* beacon = simulation_state.find_beacon(id);
        if (!beacon) continue;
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
    camera.zoom = std::clamp(std::min(horizontal, vertical), camera.minimum_zoom, camera.maximum_zoom);
    camera.position = (*low + high) * 0.5;
}

bool Application::handle_navigation_key(sf::Keyboard::Key key) {
    if (!strategic_map_visible()) return false;
    if (key == sf::Keyboard::Home) {
        return_to_ship();
        return true;
    }
    if (key == sf::Keyboard::Escape && navigation.search_open) {
        navigation.search_open = false;
        return true;
    }
    if (key == sf::Keyboard::Escape && !navigation.has_preview() && navigation.focus_beacon) {
        navigation.focus_beacon.reset();
        navigation.focus_station.reset();
        navigation.previous_route.reset();
        navigation.refusal.clear();
        return true;
    }
    if (key == sf::Keyboard::F2 && strategic_map_level == StrategicMapLevel::StarSystem) {
        navigation.search_open = !navigation.search_open;
        navigation.query.clear();
        return true;
    }
    if (navigation.search_open) {
        if (key == sf::Keyboard::Enter) {
            const auto found = navigation.matches(simulation_state, strategic_system());
            if (!found.empty()) {
                navigation.search_open = false;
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
        navigation.faction_layer = !navigation.faction_layer;
        return true;
    }
    if (key == sf::Keyboard::F4) {
        navigation.links_layer = !navigation.links_layer;
        return true;
    }
    if (key == sf::Keyboard::F5 && navigation.focus_beacon) {
        select_navigation_match({*navigation.focus_beacon, {}, navigation.focus_station});
        return true;
    }
    return false;
}

bool Application::handle_navigation_text(sf::Uint32 value) {
    if (!navigation.search_open || !strategic_map_visible()) return false;
    if (value == 8 && navigation.query.getSize()) navigation.query.erase(navigation.query.getSize() - 1);
    else if (value >= 32 && value != 127 && navigation.query.getSize() < 40) navigation.query += value;
    return true;
}

bool Application::handle_navigation_click(sf::Vector2i mouse) {
    if (!navigation.search_open || !strategic_map_visible()) return false;
    const float scale = ui_scale();
    const auto matches = navigation.matches(simulation_state, strategic_system());
    const auto top = 118.0f * scale;
    if (mouse.x >= 30.0f * scale && mouse.x < 422.0f * scale && mouse.y >= top) {
        const auto index = static_cast<std::size_t>((mouse.y - top) / (30.0f * scale));
        if (index < matches.size()) {
            navigation.search_open = false;
            select_navigation_match(matches[index]);
        }
    }
    return true;
}

void Application::draw_route_focus() {
    const auto size = window.getSize();
    const bool local = strategic_map_level == StrategicMapLevel::StarSystem;
    const auto project = [&](std::uint32_t beacon) -> std::optional<sf::Vector2f> {
        const auto* system = simulation_state.map_system_for_beacon(beacon);
        if (!system) return {};
        if (local) {
            if (system != strategic_system()) return {};
            const auto* entry = simulation_state.find_beacon(beacon);
            if (!entry) return {};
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
            if (!simulation_state.passage_open(*edge, ship) || denied) {
                const auto mid = (*a + *b) * 0.5f;
                draw_text(denied ? "× Нет допуска" : "× Закрыто", mid.x + 8, mid.y - 24, 15 * ui_scale(), amber);
            }
        }
    };
    if (navigation.previous_route) draw(*navigation.previous_route, muted, true);
    if (navigation.has_preview()) {
        for (std::size_t i = 0; i < navigation.routes.size(); ++i)
            if (i != navigation.selected) draw(navigation.routes[i], sf::Color(112, 165, 206, 175), true);
        draw(navigation.routes[navigation.selected], amber, false);
    } else if (const auto* active = simulation_state.active_route()) draw(*active, paper, false);
}

void Application::draw_navigation_ui() {
    const auto size = window.getSize();
    const float scale = ui_scale();
    const auto plate = [&](float x, float y, float w, float h) {
        sf::RectangleShape matte({std::max(0.0f, w), h});
        matte.setPosition(x, y);
        matte.setFillColor(sf::Color(9, 19, 34, 242));
        window.draw(matte);
    };
    const auto* system = strategic_system();
    const auto* galaxy = strategic_galaxy();
    const std::string scope = strategic_map_level == StrategicMapLevel::Universe ? "Вселенная"
        : strategic_map_level == StrategicMapLevel::Galaxy && galaxy ? galaxy->name
        : system ? system->name : "Карта";
    if (!navigation.search_open && !navigation.has_preview()) {
        draw_text(scope + "   /   Маршруты", 28 * scale, 60 * scale, 15 * scale, paper);
        if (size.x > 800 * scale)
            draw_text(strategic_map_level == StrategicMapLevel::StarSystem
                    ? "Home  Полёт   ·   F2  Поиск   ·   F3  Фракции   ·   F4  Связи"
                    : "Home  Полёт   ·   V  Система   ·   F3  Фракции   ·   F4  Связи",
                size.x - 475 * scale, 60 * scale, 14 * scale, muted);
    }
    if (navigation.search_open) {
        const auto found = navigation.matches(simulation_state, strategic_system());
        plate(28 * scale, 78 * scale, 400 * scale, (49 + 30 * std::max<std::size_t>(1, found.size())) * scale);
        draw_text("Поиск: " + app::as_utf8(navigation.query) + "│", 40 * scale, 88 * scale, 16 * scale, paper);
        if (found.empty()) draw_text("Станции и маяки не найдены", 40 * scale, 121 * scale, 15 * scale, muted);
        for (std::size_t i = 0; i < found.size(); ++i)
            draw_text(found[i].label, 40 * scale, (121 + 30 * i) * scale, 15 * scale, i == 0 ? paper : muted);
    }
    if (navigation.faction_layer && !navigation.search_open) {
        plate(14 * scale, 73 * scale, 348 * scale, 61 * scale);
        draw_text("Доступ · активный корабль", 26 * scale, 78 * scale, 18 * scale, paper);
        draw_text("× Запрет / закрытие  ·  влияние отдельно", 26 * scale, 104 * scale, 13 * scale, muted);
    }
    if (navigation.focus_station && !navigation.search_open) {
        if (const auto* station = simulation_state.find_station(*navigation.focus_station)) {
            const auto top = (navigation.faction_layer ? 246.0f : 73.0f) * scale;
            plate(14 * scale, top, 356 * scale, 77 * scale);
            const bool allowed = simulation_state.station_access_for_ship(
                simulation_state.active_spacecraft_id_value(), station->id);
            draw_text(station->name, 26 * scale, top + 4 * scale, 17 * scale, paper);
            draw_text(allowed ? "Станция: допуск есть" : "Станция: нет допуска",
                26 * scale, top + 28 * scale, 15 * scale, allowed ? muted : amber);
            draw_text("Маршрут — до ближайшего маяка", 26 * scale, top + 50 * scale, 13 * scale, muted);
        }
    }
    if (navigation.faction_layer && navigation.focus_beacon && !navigation.search_open) {
        const auto* node = simulation_state.route_graph().find_node_by_beacon(*navigation.focus_beacon);
        const auto* system_at = simulation_state.map_system_for_beacon(*navigation.focus_beacon);
        const auto controller = system_at ? simulation_state.system_controller(system_at->id) : std::nullopt;
        const auto& graph = simulation_state.route_graph();
        const sim::RouteEdge* selected = nullptr;
        const auto inspect = [&](const sim::Route& route) {
            if (!route.legs.empty() && !route.implicit_at(route.legs.size() - 1))
                selected = graph.find_edge(route.legs.back().edge);
        };
        if (navigation.previous_route) inspect(*navigation.previous_route);
        else if (navigation.has_preview()) inspect(navigation.routes[navigation.selected]);
        if (!selected && node) for (const auto& edge : graph.edges()) {
            if (edge.to_node_id == node->id && (!selected || edge.departure_gate_id)) selected = &edge;
            if (selected && selected->departure_gate_id) break;
        }
        const auto top = 144 * scale;
        plate(14 * scale, top, 356 * scale, 91 * scale);
        draw_text(beacon_short_name(*navigation.focus_beacon), 26 * scale, top + 5 * scale, 17 * scale, paper);
        if (selected) {
            const auto actor = simulation_state.active_spacecraft_id_value();
            const auto owner = simulation_state.gate_owner(selected->arrival_gate_id);
            const bool allowed = simulation_state.edge_access_for_ship(actor, *selected);
            const bool open = simulation_state.passage_open(*selected, actor);
            const auto weather = simulation_state.warp_weather(*selected, actor);
            draw_text(weather.blocked ? "Варп-шторм · вход закрыт" : !open ? "Переход закрыт" :
                !allowed ? "Нет допуска" : weather.warning ? "Предупреждение о шторме" :
                weather.strength > 0 ? "Помехи в варпе" : "Допуск есть",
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
    if (!navigation.refusal.empty()) {
        const float y = navigation.has_preview() ? route_preview_panel_bounds().top - 59 * scale
            : size.y - 77 * scale;
        plate(14 * scale, y, size.x - 28 * scale, 48 * scale);
        draw_text(navigation.refusal, 28 * scale, y + 3 * scale, 17 * scale, amber);
        draw_text("F5 · пересчитать    Esc · закрыть", 28 * scale, y + 25 * scale, 13 * scale, muted);
    } else if (!navigation.has_preview() && !navigation.search_open) {
        const float y = size.y - 54 * scale;
        plate(14 * scale, y, size.x - 28 * scale, 36 * scale);
        const auto hint = strategic_map_level == StrategicMapLevel::Universe ? "ЛКМ по галактике открывает её карту"
            : strategic_map_level == StrategicMapLevel::Galaxy ? "ЛКМ по системе — варианты прыжка    ·    Shift + ЛКМ — смешанный маршрут"
            : "ЛКМ по маяку — маршрут    ·    Shift + ЛКМ по пустому месту — сразу в варп";
        draw_text(status_timer > 0.0 ? status_message : hint,
            28 * scale, y + 6 * scale, 15 * scale, muted);
    }
}
