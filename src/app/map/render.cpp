#include "app/view_model.hpp"
#include "app/application.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

bool Application::route_contains_beacon(const sim::Route& route, std::uint32_t beacon_id) const {
    return std::find(route.beacon_ids.begin(), route.beacon_ids.end(), beacon_id)
        != route.beacon_ids.end();
}

bool Application::beacon_in_selected_route(std::uint32_t beacon_id) const {
    if (navigation.has_preview() && navigation.selected < navigation.routes.size()) {
        return route_contains_beacon(navigation.routes[navigation.selected], beacon_id);
    }

    if (const sim::Route* route = simulation_state.active_route()) {
        return route_contains_beacon(*route, beacon_id);
    }

    return false;
}

bool Application::beacon_in_any_preview_route(std::uint32_t beacon_id) const {
    for (const sim::Route& route : navigation.routes) {
        if (route_contains_beacon(route, beacon_id)) {
            return true;
        }
    }

    return false;
}

bool Application::beacon_near_active_ship(const sim::BeaconRead& beacon) const {
    const sim::SpacecraftRead& ship = simulation_state.active_spacecraft();
    // У NavigationBeacon нет current_system_id, поэтому систему маяка ищем по владельцу:
    // маяк чужой системы с похожими локальными координатами не считается «рядом с кораблём»
    const sim::WorldSystem* beacon_system = simulation_state.map_system_for_beacon(beacon.id);
    if (!beacon_system || beacon_system->id != ship.current_system_id) {
        return false;
    }

    const double range = std::max(beacon.activation_radius, beacon.safe_exit_radius * 4.0);
    return (beacon.body.position - ship.body.position).length_squared() <= range * range;
}

int Application::body_label_priority(const sim::CelestialRead& body) const {
    if (body.type == sim::CelestialBodyType::Star) {
        return 100;
    }

    if (body.type == sim::CelestialBodyType::Planet) {
        return 80;
    }

    if (body.type == sim::CelestialBodyType::Satellite) {
        return 35;
    }

    return 20;
}

int Application::beacon_label_priority(const sim::BeaconRead& beacon) const {
    if (navigation.destination && *navigation.destination == beacon.id) {
        return 130;
    }

    if (beacon_in_selected_route(beacon.id)) {
        return 115;
    }

    if (beacon_in_any_preview_route(beacon.id)) {
        return 95;
    }

    if (beacon_near_active_ship(beacon)) {
        return 85;
    }

    return 55;
}

bool Application::should_draw_body_label(const sim::CelestialRead& body, float screen_radius) const {
    if (body.type == sim::CelestialBodyType::Star) {
        return true;
    }

    if (body.type == sim::CelestialBodyType::Planet) {
        return screen_radius >= 1.5f || camera.zoom >= 5.0e-11;
    }

    if (body.type == sim::CelestialBodyType::Satellite) {
        return screen_radius >= 1.5f || camera.zoom >= 1.0e-8;
    }

    return false;
}

bool Application::should_draw_beacon_label(
    const sim::BeaconRead& beacon,
    const sf::Vector2f& screen_position
) const {
    const sf::Vector2u size = window.getSize();
    const float margin = 160.0f * ui_scale();

    if (screen_position.x < -margin || screen_position.y < -margin
        || screen_position.x > size.x + margin || screen_position.y > size.y + margin) {
        return false;
    }

    if (is_interstellar_beacon(beacon)
        && strategic_map_level == StrategicMapLevel::StarSystem) {
        return true;
    }

    if (navigation.destination && *navigation.destination == beacon.id) {
        return true;
    }

    if (beacon_in_selected_route(beacon.id)
        || beacon_in_any_preview_route(beacon.id)
        || beacon_near_active_ship(beacon)) {
        return true;
    }

    const double activation_screen_radius = beacon.activation_radius * camera.zoom;
    return activation_screen_radius >= 10.0 || camera.zoom >= 1.0e-9;
}

sf::FloatRect Application::label_bounds(const LabelCandidate& candidate) const {
    const float width = std::max(
        36.0f,
        static_cast<float>(candidate.text.size()) * candidate.size * 0.54f
    );
    const float height = candidate.size * 1.35f;

    return {
        candidate.position.x,
        candidate.position.y - candidate.size * 0.15f,
        width,
        height
    };
}

void Application::add_label_candidate(
    std::vector<LabelCandidate>& labels,
    const std::string& text,
    sf::Vector2f position,
    float size,
    sf::Color color,
    int priority
) const {
    if (text.empty()) {
        return;
    }

    labels.push_back({text, position, size, color, priority});
}

void Application::draw_label_candidates(std::vector<LabelCandidate>& labels) {
    std::vector<app::LabelBox> boxes;
    boxes.reserve(labels.size());
    for (const auto& label : labels) {
        const auto bounds = label_bounds(label);
        boxes.push_back({bounds.left, bounds.top, bounds.width, bounds.height, label.priority});
    }
    for (auto index : app::visible_labels(boxes, 7.0f * ui_scale())) {
        const auto& label = labels[index];
        draw_text(label.text, label.position.x, label.position.y, label.size, label.color);
    }
}

void Application::draw_orbital_regions(const sim::WorldSystem& system) {
    const auto viewport = window.getSize();
    const double diagonal = std::hypot(viewport.x, viewport.y);
    for (const auto& region : system.orbital_regions) {
        const auto* parent = sim::find_celestial_body(system, region.parent_body_id);
        if (!parent) continue;

        const auto center = world_to_screen(parent->body.position);
        const double inner = region.inner_radius_m * camera.zoom;
        const double outer = region.outer_radius_m * camera.zoom;
        const double distance = std::hypot(center.x, center.y);
        if (outer < 1 || distance + diagonal < inner || distance - diagonal > outer) continue;

        const auto color = region.kind == sim::OrbitalRegionKind::PlanetaryRing
            ? sf::Color(221, 193, 148, 72) : sf::Color(146, 174, 202, 36);
        sf::VertexArray band(sf::TriangleStrip);
        constexpr int segments = 256;
        for (int i = 0; i <= segments; ++i) {
            const double angle = 6.283185307179586 * i / segments;
            const sf::Vector2f direction(std::cos(angle), std::sin(angle));
            band.append({center + direction * static_cast<float>(inner), color});
            band.append({center + direction * static_cast<float>(outer), color});
        }
        window.draw(band);
    }
}

// Рисует реальные небесные тела в обычном режиме камеры
void Application::draw_celestial_bodies() {
    const sim::WorldSystem* viewed_system = simulation_state.find_star_system(
        camera.viewed_system_id
    );

    if (!viewed_system) {
        return;
    }

    const sim::WorldSystem& system = *viewed_system;
    const sf::Vector2u size = window.getSize();
    std::vector<LabelCandidate> labels;

    draw_orbital_regions(system);
    for (const auto& body : system.celestial_bodies) draw_body_orbit(system, body);

    for (const sim::CelestialRead& body : system.celestial_bodies) {
        const sf::Vector2f center = world_to_screen(body.body.position);
        const float cull_margin = 120.0f * ui_scale();

        if (center.x < -cull_margin || center.y < -cull_margin
            || center.x > size.x + cull_margin || center.y > size.y + cull_margin) {
            continue;
        }

        const bool star = body.type == sim::CelestialBodyType::Star;
        const bool planet = body.type == sim::CelestialBodyType::Planet;
        const float physical_radius = static_cast<float>(body.radius * camera.zoom);
        const float minimum_radius = star ? 9.0f : planet ? 5.0f : 3.5f;
        const float maximum_radius = star ? 30.0f : planet ? 16.0f : 9.0f;
        const float marker_radius = std::max(
            minimum_radius * ui_scale(),
            std::min(physical_radius, maximum_radius * ui_scale())
        );

        sf::CircleShape marker(marker_radius, 48);

        marker.setOrigin(marker_radius, marker_radius);
        marker.setPosition(center);
        marker.setFillColor(body_color(body.color, star ? 245 : 215));
        marker.setOutlineThickness(1.0f);
        marker.setOutlineColor(body_color(body.color, 245));
        window.draw(marker);

        if (physical_radius < 1.5f) {
            const float cross = std::max(4.0f, marker_radius * 0.75f);
            const sf::Vertex horizontal[]{
                sf::Vertex({center.x - cross, center.y}, body_color(body.color, 180)),
                sf::Vertex({center.x + cross, center.y}, body_color(body.color, 180))
            };
            const sf::Vertex vertical[]{
                sf::Vertex({center.x, center.y - cross}, body_color(body.color, 180)),
                sf::Vertex({center.x, center.y + cross}, body_color(body.color, 180))
            };

            window.draw(horizontal, 2, sf::Lines);
            window.draw(vertical, 2, sf::Lines);
        }

        if (should_draw_body_label(body, physical_radius)) {
            add_label_candidate(
                labels,
                body.name,
                {center.x + marker_radius + 5.0f, center.y - marker_radius - 2.0f},
                (planet || star ? 12.0f : 10.0f) * ui_scale(),
                body_color(body.color),
                body_label_priority(body)
            );
        }
    }

    draw_label_candidates(labels);
}

// Рисует эллиптическую орбиту небесного тела
void Application::draw_body_orbit(const sim::WorldSystem& system, const sim::CelestialRead& body) {
    if (!body.parent_body_id || body.orbit.semi_major_axis <= 0.0) {
        return;
    }

    const sim::CelestialRead* parent = sim::find_celestial_body(
        system,
        *body.parent_body_id
    );

    if (!parent) {
        return;
    }

    const double orbit_screen_radius = body.orbit.semi_major_axis * camera.zoom;

    if (orbit_screen_radius < 2.0 || orbit_screen_radius > 20'000.0) {
        return;
    }

    std::array<sf::Vertex, 129> vertices{};

    for (std::size_t index = 0; index < vertices.size(); index++) {
        const double eccentric_anomaly = 2.0 * sim::constants::pi
            * static_cast<double>(index) / static_cast<double>(vertices.size() - 1);
        const double local_x = body.orbit.semi_major_axis
            * (std::cos(eccentric_anomaly) - body.orbit.eccentricity);
        const double local_y = body.orbit.semi_major_axis
            * std::sqrt(1.0 - body.orbit.eccentricity * body.orbit.eccentricity)
            * std::sin(eccentric_anomaly);
        const sim::Vec2 point = parent->body.position
            + sim::rotated({local_x, local_y}, body.orbit.argument_of_periapsis);

        vertices[index] = sf::Vertex(
            world_to_screen(point),
            sf::Color(70, 120, 165, 85)
        );
    }

    window.draw(vertices.data(), vertices.size(), sf::LineStrip);
}

std::string Application::beacon_short_name(std::uint32_t beacon_id) const {
    const sim::BeaconRead* beacon = simulation_state.map_beacon(beacon_id);

    if (!beacon) {
        return "?";
    }

    return beacon->name;
}

std::string Application::route_kind_text(const sim::Route& route) const {
    if (route.total_risk >= 0.65) {
        return "Fast and risky";
    }

    if (route.total_risk <= 0.18) {
        return "Safe";
    }

    return "Balanced";
}

sf::Vector2f Application::interstellar_to_screen(const sim::Vec2& point) const {
    const sf::Vector2f center = screen_center();
    return {
        center.x + static_cast<float>((point.x - camera.position.x) * camera.zoom),
        center.y - static_cast<float>((point.y - camera.position.y) * camera.zoom)
    };
}

sim::Vec2 Application::screen_to_interstellar(sf::Vector2i point) const {
    const sf::Vector2f center = screen_center();
    return {
        camera.position.x + (point.x - center.x) / camera.zoom,
        camera.position.y - (point.y - center.y) / camera.zoom
    };
}

const sim::BeaconRead* Application::interstellar_beacon_for_system(
    const sim::WorldSystem& system
) const {
    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        if (is_interstellar_beacon(beacon)) {
            return &beacon;
        }
    }

    return nullptr;
}

void Application::draw_strategic_map() {
    if (strategic_map_level == StrategicMapLevel::Universe) {
        draw_universe_map();
        return;
    }

    if (strategic_map_level == StrategicMapLevel::Galaxy) {
        draw_interstellar_map();
        return;
    }

    draw_system_map();
}

void Application::draw_universe_map() {
    const sim::NavigationNetwork& graph = simulation_state.route_graph();

    using Pair = std::pair<std::uint32_t, std::uint32_t>;
    weather_editor.corridors.clear();
    struct Corridor {
        graph::EdgeId edge;
        const sim::WorldGalaxy* origin;
        const sim::WorldGalaxy* target;
        std::uint32_t from;
        std::uint32_t to;
        double distance;
    };
    std::map<Pair, std::vector<Corridor>> crossings;
    const bool strategy_view = observer_mode == ObserverMode::Strategy;
    if (navigation.links_layer || strategy_view) {
        for (const auto& edge : graph.edges()) {
            if (edge.type != sim::RouteEdgeType::Intergalactic) continue;
            const auto* a = graph.find_node(edge.from_node_id);
            const auto* b = graph.find_node(edge.to_node_id);
            if (!a || !b) continue;
            const auto* from = simulation_state.map_galaxy_for_beacon(a->beacon_id);
            const auto* to = simulation_state.map_galaxy_for_beacon(b->beacon_id);
            if (!from || !to || from == to) continue;
            if (from->id > to->id) {
                std::swap(from, to);
                std::swap(a, b);
            }
            auto& routes = crossings[{from->id, to->id}];
            if (std::ranges::none_of(routes, [&](const Corridor& c) {
                    return c.from == a->beacon_id && c.to == b->beacon_id;
                })) routes.push_back({edge.id, from, to, a->beacon_id, b->beacon_id, edge.distance_light_years});
        }
    }

    // Два конца одного коридора получают общую кривую для обоих направлений.
    struct Track {
        sf::Vector2f start;
        sf::Vector2f delta;
        sf::Vector2f bend;

        sf::Vector2f point(float t) const {
            return start + delta * t + bend * (4.f * t * (1.f - t));
        }
    };
    std::map<Pair, Track> tracks;
    for (const auto& [pair, routes] : crossings) {
        for (std::size_t i = 0; i < routes.size(); ++i) {
            const auto& route = routes[i];
            const auto a = interstellar_to_screen(route.origin->universe_position_ly);
            const auto b = interstellar_to_screen(route.target->universe_position_ly);
            const auto delta = b - a;
            const float length = std::hypot(delta.x, delta.y);
            if (length < 1.f) continue;
            const sf::Vector2f normal{-delta.y / length, delta.x / length};
            const auto shift = (static_cast<float>(i) - (routes.size() - 1) * .5f) * 44.f * ui_scale();
            const Track path{a, delta, normal * shift};
            tracks.emplace(Pair{route.from, route.to}, path);
            tracks.emplace(Pair{route.to, route.from}, Track{b, -delta, path.bend});
            const auto& edge = *graph.find_edge(route.edge);
            const auto weather = simulation_state.warp_weather(edge, strategy_view ? 0 : simulation_state.active_spacecraft_id_value());
            const auto color = weather.blocked ? sf::Color(255, 105, 118) :
                weather.strength > 0 ? sf::Color(246, 180, 90) : sf::Color(161, 154, 246, 165);
            const auto mid = path.point(.5f);
            if (strategy_view) weather_editor.corridors.emplace_back(mid, route.edge);
            if (weather.strength > 0 || weather.warning)
                draw_front(mid, 22 * ui_scale(), weather.strength, weather.warning);
            std::array<sf::Vertex, 33> line;
            for (std::size_t k = 0; k < line.size(); ++k)
                line[k] = sf::Vertex(path.point(k / 32.f), color);
            window.draw(line.data(), weather.blocked ? 32 : 33, weather.blocked ? sf::Lines : sf::LineStrip);
            if (weather.blocked) {
                const auto a = sf::Vector2f(6, 6) * ui_scale();
                const auto b = sf::Vector2f(6, -6) * ui_scale();
                const sf::Vertex cross[]{{mid - a, color}, {mid + a, color}, {mid - b, color}, {mid + b, color}};
                window.draw(cross, 4, sf::Lines);
            } else if (weather_editor.open) {
                sf::CircleShape target(6 * ui_scale(), 4);
                target.setOrigin(6 * ui_scale(), 6 * ui_scale());
                target.setPosition(mid);
                target.setFillColor(color);
                window.draw(target);
            }
            if (length < 270 * ui_scale()) continue;
            const auto middle = path.point(.5f);
            const auto* source = simulation_state.map_system_for_beacon(route.from);
            const auto* destination = simulation_state.map_system_for_beacon(route.to);
            const auto label = strategy_view ? source->name + "  —  " + destination->name :
                route.distance >= 1e6 ? fixed(route.distance / 1e6, 2) + " Mly" : fixed(route.distance, 1) + " ly";
            const auto status = weather.blocked ? std::string("Закрыт · ") +
                (weather.clears ? "до " + std::to_string((weather.clears - simulation_state.tick() + travel::ticks_per_second - 1) /
                travel::ticks_per_second) + " с" : "шторм") : weather.warning ? std::string("Прогноз шторма") :
                weather.strength > 0 ? std::string("Помехи") : std::string{};
            const auto y = middle.y + (shift > 0 ? 30 : -49) * ui_scale();
            draw_text(label, middle.x - 68 * ui_scale(), y, 14 * ui_scale(), {200, 194, 255});
            if (!status.empty()) draw_text(status, middle.x - 68 * ui_scale(),
                y + (shift > 0 ? 18 : -18) * ui_scale(), 14 * ui_scale(), color);
        }
    }
    if (strategy_view && !tracks.empty()) {
        for (const auto& vessel : simulation_state.spacecrafts()) {
            const auto& warp = vessel.warp_drive;
            const auto next = warp.execution.current_route_index + 1;
            const auto& ids = warp.execution.route.beacon_ids;
            if (warp.execution.state != sim::WarpState::Transit || next >= ids.size()) continue;
            const auto it = tracks.find({ids[next - 1], ids[next]});
            if (it == tracks.end()) continue;
            sf::CircleShape dot(3, 4);
            dot.setOrigin(3, 3);
            dot.setFillColor({251, 235, 199});
            dot.setPosition(it->second.point(static_cast<float>(warp.transit_progress_at(simulation_state.tick()))));
            window.draw(dot);
        }
    }

    std::vector<LabelCandidate> labels;

    for (const sim::WorldGalaxy& galaxy : simulation_state.atlas()) {
        const sf::Vector2f center = interstellar_to_screen(galaxy.universe_position_ly);
        const bool active = simulation_state.map_galaxy_for_system(
            simulation_state.active_star_system_id_value()
        ) == &galaxy;
        const float radius = (active ? 12.0f : 10.0f) * ui_scale();
        sf::CircleShape marker(radius, 48);

        marker.setOrigin(radius, radius);
        marker.setPosition(center);
        marker.setFillColor(active ? sf::Color(120, 255, 170, 230)
                                   : sf::Color(160, 185, 255, 210));
        marker.setOutlineThickness(1.5f);
        marker.setOutlineColor(active ? sf::Color(170, 255, 200)
                                      : sf::Color(200, 215, 255));
        window.draw(marker, sf::BlendAdd);

        add_label_candidate(
            labels,
            galaxy.name,
            {center.x + radius + 7.0f, center.y - radius - 17.0f * ui_scale()},
            13.0f * ui_scale(),
            active ? sf::Color(155, 255, 190) : sf::Color(185, 205, 255),
            active ? 130 : 100
        );
    }

    draw_label_candidates(labels);
}

void Application::draw_interstellar_map() {
    if (simulation_state.atlas().empty()) {
        return;
    }

    const sim::WorldGalaxy* selected_galaxy = strategic_galaxy();

    if (!selected_galaxy) {
        return;
    }

    const sim::WorldGalaxy& galaxy = *selected_galaxy;
    std::vector<LabelCandidate> labels;
    const auto now = simulation_state.tick();
    for (auto id : simulation_state.storms()) {
        const auto& storm = *simulation_state.storm_by_id(id);
        if (storm.corridor || storm.galaxy != galaxy.id || (now < storm.start && !storm.predictable)) continue;
        const auto center = interstellar_to_screen(storm.center(now));
        const auto radius = static_cast<float>(storm.radius * camera.zoom);
        const bool forecast = now < storm.start;
        draw_front(center, radius, storm.intensity(now), forecast || (now == storm.start && storm.predictable));
        const auto left = (forecast ? storm.start : storm.end()) - now;
        const auto seconds = std::to_string((left + travel::ticks_per_second - 1) / travel::ticks_per_second);
        const auto caption = forecast ? "Шторм через " + seconds + " с" :
            "Шторм " + fixed(100 * storm.intensity(now), 0) + "% · " + seconds + " с";
        if (radius > 16 && radius < window.getSize().y) {
            const auto unit = ui_scale();
            const auto r = radius + 9 * unit;
            const sf::Vector2f options[]{{r, -9 * unit}, {-r - 142 * unit, -9 * unit},
                {-65 * unit, r}, {-65 * unit, -r - 18 * unit},
                {r + 80 * unit, -45 * unit}, {-r - 222 * unit, -45 * unit},
                {r + 140 * unit, 32 * unit}, {-r - 282 * unit, 32 * unit}};
            for (auto offset : options) {
                const auto p = center + offset;
                const sf::FloatRect area(p.x - 12 * unit, p.y - 12 * unit, 166 * unit, 42 * unit);
                if (area.left < 0 || area.top < 56 * unit || area.left + area.width > window.getSize().x ||
                    area.top + area.height > window.getSize().y) continue;
                if (std::ranges::any_of(galaxy.star_systems, [&](const auto& system) {
                    return area.contains(interstellar_to_screen(system.interstellar_position_ly));
                })) continue;
                if (offset.x > r || offset.x < -r - 142 * unit) {
                    const auto tip = p + sf::Vector2f(offset.x > 0 ? -6 * unit : 148 * unit, 9 * unit);
                    const auto delta = tip - center;
                    const auto base = center + delta * (radius / std::hypot(delta.x, delta.y));
                    const sf::Vertex leader[]{{base, {205, 182, 255, 200}}, {tip, {205, 182, 255, 110}}};
                    window.draw(leader, 2, sf::Lines);
                }
                add_label_candidate(labels, caption, p, 14 * unit, {222, 188, 255}, 200);
                break;
            }
        }
        if (storm.velocity.length_squared() > 0) {
            const auto end = interstellar_to_screen(storm.center(storm.end()));
            const auto delta = end - center;
            const auto length = std::hypot(delta.x, delta.y);
            if (length > 8) {
                const auto d = delta * (5.f / length);
                const sf::Vector2f side{-d.y, d.x};
                const sf::Color tint(205, 190, 255, 168);
                const sf::Vertex arrow[]{{center,tint},{end,tint},{end,tint},{end - d * 2.f + side,tint},
                    {end,tint},{end - d * 2.f - side,tint}};
                window.draw(arrow, 6, sf::Lines);
            }
        }
    }
    const bool overview = camera.zoom < galaxy_map_zoom(galaxy) *
        (observer_mode == ObserverMode::Strategy ? 3.0 : 1.25);
    const sim::NavigationNetwork& graph = simulation_state.route_graph();

    for (const sim::RouteEdge& edge : graph.edges()) {
        if (!navigation.links_layer && !(observer_mode == ObserverMode::Strategy)) continue;
        if (edge.type != sim::RouteEdgeType::Interstellar
            || edge.from_node_id > edge.to_node_id) {
            continue;
        }

        const sim::RouteNode* from_node = graph.find_node(edge.from_node_id);
        const sim::RouteNode* to_node = graph.find_node(edge.to_node_id);

        if (!from_node || !to_node) {
            continue;
        }

        const sim::WorldSystem* from_system = simulation_state.map_system_for_beacon(
            from_node->beacon_id
        );
        const sim::WorldSystem* to_system = simulation_state.map_system_for_beacon(
            to_node->beacon_id
        );

        const sim::WorldGalaxy* from_galaxy = simulation_state.map_galaxy_for_system(
            from_system ? from_system->id : 0
        );
        const sim::WorldGalaxy* to_galaxy = simulation_state.map_galaxy_for_system(
            to_system ? to_system->id : 0
        );

        if (!from_system || !to_system || from_system->id == to_system->id
            || from_galaxy != &galaxy || to_galaxy != &galaxy) {
            continue;
        }

        const auto weather = simulation_state.warp_weather(edge, observer_mode == ObserverMode::Strategy ?
            0 : simulation_state.active_spacecraft_id_value());
        const auto color = weather.blocked ? sf::Color(255, 103, 129, 210) :
            weather.strength > 0 ? sf::Color(245, 180, 96, 165) : sf::Color(163, 169, 159, 66);
        const sf::Vector2f from = interstellar_to_screen(from_system->interstellar_position_ly);
        const sf::Vector2f to = interstellar_to_screen(to_system->interstellar_position_ly);
        if (weather.blocked) {
            sf::VertexArray dashes(sf::Lines);
            for (int i = 0; i < 16; ++i) dashes.append({from + (to - from) * (i / 15.f), color});
            window.draw(dashes);
        } else {
            const sf::Vertex line[]{{from, color}, {to, color}};
            window.draw(line, 2, sf::Lines);
        }

        if ((observer_mode == ObserverMode::Strategy ||
            std::hypot(to.x - from.x, to.y - from.y) < 145 * ui_scale())) continue;
        const sf::Vector2f middle{(from.x + to.x) * 0.5f, (from.y + to.y) * 0.5f};
        draw_text(
            fixed(edge.distance_light_years, 1) + " ly",
            middle.x + 6.0f,
            middle.y - 16.0f,
            10.0f * ui_scale(),
            sf::Color(130, 220, 255, 185)
        );
    }


    std::map<std::uint32_t, bool> demand;
    for (const auto& [id, depot] : game.civilians().depots()) {
        if (const auto* site = simulation_state.map_system_for_beacon(depot.beacon))
            demand[site->id] |= depot.shortage() > 0;
    }
    for (const sim::WorldSystem& system : galaxy.star_systems) {
        const sf::Vector2f center = interstellar_to_screen(system.interstellar_position_ly);
        const bool active = system.id == simulation_state.active_star_system_id_value();
        const auto* port = interstellar_beacon_for_system(system);
        const bool settled = demand.contains(system.id);
        const bool deficit = settled && demand.at(system.id);
        const float radius = (active ? 8.0f : settled ? 5.0f : 2.0f) * ui_scale();

        sf::CircleShape marker(radius, 48);

        marker.setOrigin(radius, radius);
        marker.setPosition(center);
        const auto color = active ? sf::Color(255, 242, 207) : deficit ? sf::Color(235, 169, 91)
            : settled ? sf::Color(125, 212, 196) : sf::Color(125, 137, 151);
        marker.setFillColor(color);
        marker.setOutlineColor({color.r, color.g, color.b, 58});
        marker.setOutlineThickness(settled ? 4.0f : 1.0f);
        window.draw(marker, sf::BlendAdd);
        if (observer_mode == ObserverMode::Strategy) {
            const auto ring = [&](float size, sf::Color tint) {
                sf::CircleShape circle(size * ui_scale(), 36);
                circle.setOrigin(circle.getRadius(), circle.getRadius());
                circle.setPosition(center);
                circle.setFillColor(sf::Color::Transparent);
                circle.setOutlineColor(tint);
                circle.setOutlineThickness(1.6f * ui_scale());
                window.draw(circle);
            };
            const auto* node = port ? graph.find_node_by_beacon(port->id) : nullptr;
            if (node) {
                for (auto id : graph.outgoing_edges(node->id)) {
                    if (graph.find_edge(id)->type == sim::RouteEdgeType::Intergalactic) {
                        ring(12, {171, 158, 255});
                        break;
                    }
                }
            }
            if (system.id == strategy.inspected_system) ring(16, {245, 232, 198});
        }
        if (overview && !settled && !active) continue;

        add_label_candidate(
            labels,
            system.name,
            {center.x + radius + 6.0f, center.y - radius - 4.0f},
            12.0f * ui_scale(),
            sf::Color(219, 219, 209),
            active ? 120 : 90
        );

        const sim::BeaconRead* beacon = interstellar_beacon_for_system(system);

        if (beacon && (beacon_in_selected_route(beacon->id)
            || beacon_in_any_preview_route(beacon->id)
            || (navigation.destination && *navigation.destination == beacon->id))) {
            add_label_candidate(
                labels,
                "Межзвёздный маяк",
                {center.x + radius + 6.0f, center.y + radius + 8.0f},
                10.0f * ui_scale(),
                sf::Color(222, 222, 209),
                110
            );
        }
    }

    if (observer_mode == ObserverMode::Strategy) {
        for (const auto& vessel : simulation_state.spacecrafts()) {
            const auto& warp = vessel.warp_drive;
            const auto next = warp.execution.current_route_index + 1;
            if (warp.execution.state != sim::WarpState::Transit || next >= warp.execution.route.beacon_ids.size()) continue;
            const auto* source = simulation_state.map_system_for_beacon(warp.execution.route.beacon_ids[next - 1]);
            const auto* destination = simulation_state.map_system_for_beacon(warp.execution.route.beacon_ids[next]);
            if (!source || !destination || simulation_state.map_galaxy_for_system(source->id) != &galaxy ||
                simulation_state.map_galaxy_for_system(destination->id) != &galaxy) continue;
            const auto a = interstellar_to_screen(source->interstellar_position_ly);
            const auto b = interstellar_to_screen(destination->interstellar_position_ly);
            const float progress = static_cast<float>(warp.transit_progress_at(simulation_state.tick()));
            sf::CircleShape dot(3, 4);
            dot.setOrigin(3, 3);
            dot.setFillColor(sf::Color(251, 235, 199));
            dot.setPosition(a + (b - a) * progress);
            window.draw(dot);
        }
    }
    draw_label_candidates(labels);
}

// Рисует карту звёздной системы, маяки и граф маршрутов
// Выноски сохраняют физическую точку и дают отдельную область выбора даже при совпадении орбит.
void Application::draw_system_labels(std::vector<LabelCandidate>& labels, std::vector<sf::FloatRect>& occupied) {
    beacon_labels.clear();
    if (!font_loaded) return;
    const float unit = ui_scale();
    const auto screen = window.getSize();
    const float bottom = observer_mode == ObserverMode::Strategy ?
        strategy_panel_bounds().top - 56 * unit : screen.y - 20 * unit;
    std::stable_sort(labels.begin(), labels.end(), [](const auto& a, const auto& b) {
        return a.priority > b.priority;
    });
    const auto mouse = sf::Vector2f(sf::Mouse::getPosition(window));
    for (const auto& label : labels) {
        const auto point = label.position;
        if (point.x < 0 || point.y < 56 * unit || point.x >= screen.x || point.y >= bottom) continue;
        const sf::Text text(utf8(label.text), font, static_cast<unsigned>(label.size));
        const auto ink = text.getLocalBounds();
        const float width = std::ceil(ink.width + 14 * unit);
        const float height = std::ceil(ink.height + 8 * unit);
        // Пробуем обе стороны, затем соседние строки. При переполнении скрываем младшую подпись.
        for (int attempt = 0; attempt < 34; ++attempt) {
            const bool left = attempt % 2;
            const int row = ((attempt + 2) / 4) * (attempt % 4 < 2 ? 1 : -1);
            const float gap = (row ? 32 : 14) * unit;
            const float x = point.x + (left ? -gap - width : gap);
            const float y = std::round(point.y - height / 2 + row * 24 * unit);
            const sf::FloatRect area{std::round(x), y, width, height};
            if (x < 8 * unit || x + width > screen.x - 8 * unit || y < 62 * unit || y + height > bottom) continue;
            const sf::FloatRect bounds{area.left - 2 * unit, y - 2 * unit, width + 4 * unit, height + 4 * unit};
            if (std::ranges::any_of(occupied, [&](const auto& box) { return bounds.intersects(box); })) continue;
            occupied.push_back(bounds);
            if (label.beacon || label.station) beacon_labels.push_back({area, label.beacon, label.station});
            const bool hover = (label.beacon || label.station) && area.contains(mouse);
            const sf::Vector2f end{area.left + (left ? width : 0), y + height / 2};
            auto tint = label.color;
            tint.a = hover ? 255 : 140;
            const sf::Vertex leader[]{sf::Vertex(point, tint), sf::Vertex(end, tint)};
            window.draw(leader, 2, sf::Lines);
            sf::RectangleShape backdrop({width, height});
            backdrop.setPosition(area.left, y);
            backdrop.setFillColor(hover ? sf::Color(23, 71, 88, 245) : sf::Color(5, 9, 17, 222));
            window.draw(backdrop);
            draw_text(label.text, area.left + 7 * unit - ink.left, y + 4 * unit - ink.top, label.size, label.color);
            break;
        }
    }
}

void Application::draw_system_map() {
    const sim::WorldSystem* map_system = strategic_system();

    if (!map_system) {
        return;
    }

    const sim::WorldSystem& system = *map_system;
    const sim::NavigationNetwork& graph = simulation_state.route_graph();
    std::vector<LabelCandidate> labels;
    std::vector<sf::FloatRect> occupied;
    const auto reserve_marker = [&](sf::Vector2f center, float radius) {
        const auto half = radius + 3.f * ui_scale();
        occupied.emplace_back(center.x - half, center.y - half, 2 * half, 2 * half);
    };

    draw_orbital_regions(system);
    for (const auto& body : system.celestial_bodies) draw_body_orbit(system, body);

    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        const sim::CelestialRead* parent = sim::find_celestial_body(
            system,
            beacon.parent_body_id
        );
        const bool interstellar = is_interstellar_beacon(beacon);

        if (!parent) {
            continue;
        }

        const float orbit_radius = static_cast<float>(
            (beacon.body.position - parent->body.position).length() * camera.zoom
        );

        if (orbit_radius > 3.0f && orbit_radius < 20'000.0f) {
            sf::CircleShape orbit(orbit_radius, 160);
            const sf::Vector2f parent_screen = world_to_screen(parent->body.position);

            orbit.setOrigin(orbit_radius, orbit_radius);
            orbit.setPosition(parent_screen);
            orbit.setFillColor(sf::Color::Transparent);
            orbit.setOutlineThickness(1.0f);
            orbit.setOutlineColor(interstellar
                ? sf::Color(157, 166, 157, 32)
                : sf::Color(157, 166, 157, 49));
            window.draw(orbit);
        }

    }

    for (const sim::RouteEdge& edge : graph.edges()) {
        if (!navigation.links_layer && !(observer_mode == ObserverMode::Strategy)) continue;
        if (edge.from_node_id > edge.to_node_id) {
            continue;
        }

        const sim::RouteNode* from_node = graph.find_node(edge.from_node_id);
        const sim::RouteNode* to_node = graph.find_node(edge.to_node_id);

        if (!from_node || !to_node) {
            continue;
        }

        const sim::WorldSystem* from_system = simulation_state.map_system_for_beacon(
            from_node->beacon_id
        );
        const sim::WorldSystem* to_system = simulation_state.map_system_for_beacon(
            to_node->beacon_id
        );

        if (!from_system || !to_system
            || from_system->id != system.id || to_system->id != system.id) {
            continue;
        }

        const sim::BeaconRead* from_beacon = simulation_state.find_beacon(
            from_node->beacon_id
        );
        const sim::BeaconRead* to_beacon = simulation_state.find_beacon(
            to_node->beacon_id
        );

        if (!from_beacon || !to_beacon) {
            continue;
        }

        const auto weather = simulation_state.warp_weather(edge, observer_mode == ObserverMode::Strategy ?
            0 : simulation_state.active_spacecraft_id_value());
        const auto color = weather.blocked ? sf::Color(255, 103, 129, 210) :
            weather.strength > 0 ? sf::Color(245, 180, 96, 165) : sf::Color(163, 169, 159, 66);
        const sf::Vector2f from_point = world_to_screen(from_beacon->body.position);
        const sf::Vector2f to_point = world_to_screen(to_beacon->body.position);
        const float margin = 180.0f * ui_scale();
        const sf::Vector2u window_size = window.getSize();
        const float left = std::min(from_point.x, to_point.x);
        const float right = std::max(from_point.x, to_point.x);
        const float top = std::min(from_point.y, to_point.y);
        const float bottom = std::max(from_point.y, to_point.y);

        if (right < -margin || left > window_size.x + margin
                || bottom < -margin || top > window_size.y + margin) {
            continue;
        }

        const sf::Vertex line[]{
            sf::Vertex(from_point, color),
            sf::Vertex(to_point, color)
        };
        window.draw(line, 2, sf::Lines);
    }

    for (const sim::CelestialRead& body : system.celestial_bodies) {
        const sf::Vector2f center = world_to_screen(body.body.position);

        const float physical_radius = static_cast<float>(body.radius * camera.zoom);
        const float marker_radius = std::max(
            body.type == sim::CelestialBodyType::Star ? 7.0f : 3.0f,
            std::min(physical_radius, body.type == sim::CelestialBodyType::Star ? 26.0f : 12.0f)
        );
        sf::CircleShape marker(marker_radius, 48);

        marker.setOrigin(marker_radius, marker_radius);
        marker.setPosition(center);
        marker.setFillColor(body_color(body.color));
        window.draw(marker);
        reserve_marker(center, marker_radius);
        if (should_draw_body_label(body, physical_radius)) {
            add_label_candidate(
                labels,
                body.name,
                center,
                12.0f * ui_scale(),
                body_color(body.color),
                body_label_priority(body)
            );
        }
    }

    const auto owner = game.civilians().strategy_faction();
    if (owner) {
        for (const auto& [id, deposit] : game.discoveries(*owner)) {
            if (deposit.system != system.id || !deposit.remaining) continue;
            const auto* body = sim::find_celestial_body(system, deposit.parent);
            const auto point = body->body.position + deposit.offset_at(body->mass, simulation_state.time());
            const auto center = world_to_screen(point);
            const bool ice = deposit.mineral == sim::Mineral::Ice;
            const sf::Color tint = ice ? sf::Color(145, 190, 255) : sf::Color(249, 179, 100);
            const float size = 8 * ui_scale();
            sf::CircleShape marker(size, 6);
            marker.setOrigin(size, size);
            marker.setPosition(center);
            marker.setFillColor(sf::Color::Transparent);
            marker.setOutlineColor(tint);
            marker.setOutlineThickness(1.5f);
            window.draw(marker);
            reserve_marker(center, size);
            add_label_candidate(labels, std::string(ice ? "Лёд · " : "Руда · ") +
                std::to_string(deposit.remaining), center,
                12 * ui_scale(), tint, 60);
        }
    }

    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        const sf::Vector2f center = world_to_screen(beacon.body.position);
        const float radius = 5.0f * ui_scale();
        sf::CircleShape marker(radius, 24);

        marker.setOrigin(radius, radius);
        marker.setPosition(center);
        marker.setFillColor(sf::Color(40, 220, 255, 130));
        marker.setOutlineThickness(1.4f);
        marker.setOutlineColor(sf::Color(150, 245, 255, 230));
        window.draw(marker, sf::BlendAdd);

        reserve_marker(center, radius);
        if (observer_mode == ObserverMode::Strategy) {
            bool grouped = false;
            for (const auto& port : game.outposts()) {
                if (port.beacon != beacon.id) continue;
                const auto* station = simulation_state.find_station(port.station);
                if (!station) continue;
                const auto anchor = world_to_screen(station->structural_origin());
                const auto delta = anchor - center;
                if (std::hypot(delta.x, delta.y) < 18 * ui_scale()) grouped = true;
                else {
                    sf::CircleShape icon(radius, 4);
                    icon.setOrigin(radius, radius);
                    icon.setPosition(anchor);
                    icon.setFillColor(sf::Color(120, 222, 209));
                    window.draw(icon);
                    reserve_marker(anchor, radius);
                }
                labels.push_back({"Станция №" + std::to_string(port.station), anchor, 13.f * ui_scale(),
                                  sf::Color(145, 235, 255), 95, 0, port.station});
            }
            if (grouped) continue;
        }
        if (should_draw_beacon_label(beacon, center)) {
            const auto title = observer_mode == ObserverMode::Strategy ? "Маяк №" + std::to_string(beacon.id) : beacon.name;
            labels.push_back({title, center, 13.f * ui_scale(), sf::Color(145, 235, 255),
                              std::max(90, beacon_label_priority(beacon)), beacon.id});
        }
    }

    for (const sim::SpacecraftRead& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(system.id)
            || ship.id != simulation_state.active_spacecraft_id_value()) {
            continue;
        }

        const sf::Vector2f center = world_to_screen(ship.body.position);
        sf::CircleShape marker(4.0f * ui_scale(), 20);

        marker.setOrigin(marker.getRadius(), marker.getRadius());
        marker.setPosition(center);
        marker.setFillColor(ship.id == simulation_state.active_spacecraft_id_value()
            ? sf::Color(120, 255, 170)
            : sf::Color(100, 185, 255));
        window.draw(marker, sf::BlendAdd);
        reserve_marker(center, marker.getRadius());
    }

    draw_system_labels(labels, occupied);
}

// Рисует маяки как реальные навигационные объекты в локальном мире
void Application::draw_navigation_beacons() {
    const sim::WorldSystem* viewed_system = simulation_state.find_star_system(
        camera.viewed_system_id
    );

    if (!viewed_system) {
        return;
    }

    const sim::WorldSystem& system = *viewed_system;
    const sf::Vector2u size = window.getSize();
    std::vector<LabelCandidate> labels;

    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        const sf::Vector2f center = world_to_screen(beacon.body.position);
        const float activation_radius = static_cast<float>(beacon.activation_radius * camera.zoom);

        if (center.x < -80.0f || center.y < -80.0f
            || center.x > size.x + 80.0f || center.y > size.y + 80.0f) {
            continue;
        }

        if (activation_radius > 8.0f && activation_radius < 8'000.0f) {
            sf::CircleShape activation(activation_radius, 96);

            activation.setOrigin(activation_radius, activation_radius);
            activation.setPosition(center);
            activation.setFillColor(sf::Color(20, 170, 255, 14));
            activation.setOutlineThickness(1.0f);
            activation.setOutlineColor(sf::Color(80, 220, 255, 70));
            window.draw(activation, sf::BlendAdd);
        }

        const float marker_radius = std::max(7.0f, static_cast<float>(12.0 * ui_scale()));
        sf::ConvexShape marker(4);

        marker.setPoint(0, {center.x, center.y - marker_radius});
        marker.setPoint(1, {center.x + marker_radius, center.y});
        marker.setPoint(2, {center.x, center.y + marker_radius});
        marker.setPoint(3, {center.x - marker_radius, center.y});
        marker.setFillColor(sf::Color(20, 165, 215, 120));
        marker.setOutlineThickness(1.5f);
        marker.setOutlineColor(sf::Color(145, 245, 255, 230));
        window.draw(marker, sf::BlendAdd);

        if (should_draw_beacon_label(beacon, center)) {
            const auto& network = simulation_state.route_graph();
            const auto* node = network.find_node_by_beacon(beacon.id);
            bool gate = false;
            if (node) {
                for (auto id : network.outgoing_edges(node->id))
                    if (network.find_edge(id)->departure_gate_id) gate = true;
            }
            const auto& ports = game.outposts();
            const auto port = std::ranges::find(ports, beacon.id, &sim::Outpost::beacon);
            auto name = beacon.name;
            if (port != ports.end()) {
                const auto* station = simulation_state.find_station(port->station);
                if (!station || (station->structural_origin() - beacon.body.position).length() * camera.zoom > 32 * ui_scale())
                    name = system.name + (gate ? " / Маяк и ворота" : " / Маяк");
            }
            add_label_candidate(
                labels,
                name,
                {center.x + marker_radius + 5.0f, center.y - marker_radius},
                12.0f * ui_scale(),
                sf::Color(145, 235, 255),
                beacon_label_priority(beacon)
            );
        }
    }

    draw_label_candidates(labels);
}
