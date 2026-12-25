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

namespace {

std::string_view beacon_sprite(const sim::BeaconRead& beacon) {
    return beacon.type == sim::NavigationBeaconType::Interstellar ? "stellar_beacon" : "local_beacon";
}

} // namespace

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

        const bool ring = region.kind == sim::OrbitalRegionKind::PlanetaryRing;
        const auto color = ring ? sf::Color(221, 193, 148, 48) : sf::Color(146, 174, 202, 16);
        // Вблизи отдельного тела дуга пояса может лежать за пределами точности float.
        if (inner > diagonal * 300.) continue;
        const int segments = std::clamp(int(4 * std::sqrt(outer)), 48, 768);
        const auto strips = ring ? 7 : 3;
        sf::VertexArray band(sf::Triangles);
        sf::VertexArray fragments(sf::Points);
        std::minstd_rand rng(region.parent_body_id);
        const auto unit = [&] { return double(rng()) / rng.max(); };
        for (int j = 0; j < strips; ++j) {
            const double step = (outer - inner) / strips;
            const auto start = float(inner + j * step);
            const auto end = float(start + step * (.70 + .28 * unit()));
            auto dust = color;
            dust.a = sf::Uint8(color.a * (.5 + unit()));
            sf::Vector2f last(1, 0);
            for (int i = 1; i <= segments; ++i) {
                const double angle = 2 * sim::constants::pi * i / segments;
                const sf::Vector2f next(std::cos(angle), std::sin(angle));
                for (auto v : {last * start, last * end, next * start, next * start, last * end, next * end})
                    band.append({center + v, dust});
                last = next;
            }
            if (outer < 18) continue;
            for (int i = 0; i < (ring ? 260 : 620); ++i) {
                const auto angle = unit() * 2 * sim::constants::pi;
                const auto r = start + unit() * (end - start);
                const auto p = center + sf::Vector2f(std::cos(angle) * r, std::sin(angle) * r);
                auto rock = color;
                rock.a = sf::Uint8((55 + 140 * unit()) * std::clamp((outer - 18.) / 90., 0., 1.));
                if (p.x >= 0 && p.y >= 0 && p.x < viewport.x && p.y < viewport.y)
                    fragments.append({p, rock});
            }
        }
        window.draw(band);
        window.draw(fragments);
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
    std::vector<LabelCandidate> labels;

    draw_orbital_regions(system);
    for (const auto& body : system.celestial_bodies) draw_body_orbit(system, body);

    for (const sim::CelestialRead& body : system.celestial_bodies) {
        const sf::Vector2f center = world_to_screen(body.body.position);
        const float marker_radius = draw_globe(system, body);
        if (!marker_radius) continue;
        const float physical_radius = static_cast<float>(body.radius * camera.zoom);
        const bool major = body.type != sim::CelestialBodyType::Satellite;
        if (!panels_hidden && should_draw_body_label(body, physical_radius)) {
            add_label_candidate(
                labels,
                body.name,
                {center.x + marker_radius + 5.0f, center.y - marker_radius - 2.0f},
                (major ? 12.0f : 10.0f) * ui_scale(),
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
    for (const auto& galaxy : simulation_state.atlas()) {
        const auto center = interstellar_to_screen(galaxy.universe_position_ly);
        const auto radius = 105.f * ui_scale() * std::clamp(camera.zoom / universe_map_zoom(), .42, 2.4);
        draw_sky_layer(SkyLayer::Galaxy, center, static_cast<float>(radius), galaxy.id * 3.2f, 1.35f);
    }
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
    if (navigation.links_layer || strategy_view || observer_mode == ObserverMode::Sandbox) {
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
            const auto weather = simulation_state.warp_weather(edge, strategy_view ? 0 : observed_object.value_or(simulation_state.active_spacecraft_id_value()));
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
            observer_mode == ObserverMode::Sandbox ? camera.viewed_system_id :
                simulation_state.active_star_system_id_value()
        ) == &galaxy;
        const float radius = (active ? 6.f : 4.f) * ui_scale();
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
    const auto extent = std::min(window.getSize().x, window.getSize().y);
    draw_sky_layer(SkyLayer::Galaxy, interstellar_to_screen(galaxy_map_center(galaxy)),
                   static_cast<float>(.82 * extent * camera.zoom / galaxy_map_zoom(galaxy)), galaxy.id * 3.2f, .52f);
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
        if (!navigation.links_layer && observer_mode == ObserverMode::Off) continue;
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
    const bool observing = observer_mode == ObserverMode::Sandbox;
    const auto* watched_ship = observing && observed_object ? simulation_state.find_spacecraft(*observed_object) : nullptr;
    const auto* watched_station = observing && observed_object ? simulation_state.find_station(*observed_object) : nullptr;
    const auto highlighted = watched_ship ? watched_ship->current_system_id :
        watched_station ? watched_station->current_system_id : simulation_state.active_star_system_id_value();
    for (const sim::WorldSystem& system : galaxy.star_systems) {
        const sf::Vector2f center = interstellar_to_screen(system.interstellar_position_ly);
        const bool active = system.id == highlighted;
        const auto* port = interstellar_beacon_for_system(system);
        const bool settled = demand.contains(system.id);
        const bool deficit = settled && demand.at(system.id);
        const float radius = (active ? 6.0f : settled ? 4.0f : 2.0f) * ui_scale();

        sf::CircleShape marker(radius, 48);

        marker.setOrigin(radius, radius);
        marker.setPosition(center);
        const auto color = active ? sf::Color(255, 194, 104) : observing ? sf::Color(126, 201, 255) : deficit ? sf::Color(235, 169, 91)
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
        if (overview && !active && (observing || !settled) &&
            system.id != strategy.inspected_system) continue;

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
    if (!font_loaded || panels_hidden) return;
    const float unit = ui_scale();
    const auto screen = window.getSize();
    const float bottom = observer_mode == ObserverMode::Strategy ?
        strategy_panel_bounds().top - 56 * unit : screen.y - 20 * unit;
    std::stable_sort(labels.begin(), labels.end(), [](const auto& a, const auto& b) {
        return a.priority > b.priority;
    });
    const auto mouse = sf::Vector2f(sf::Mouse::getPosition(window));
    const bool interactive = !roster.open && !weather_editor.open && !navigation.search_open;
    for (const auto& label : labels) {
        const auto point = label.position;
        if (point.x < 0 || point.y < 56 * unit || point.x >= screen.x || point.y >= bottom) continue;
        const sf::Text text(utf8(label.text), font, static_cast<unsigned>(label.size));
        const auto ink = text.getLocalBounds();
        // В тесной группе значок переносим к подписи, оставляя привязку в точных координатах.
        const bool icon = !label.icon.empty() && object_textures.contains(label.icon);
        const float inset = icon ? 26 * unit : 0.f;
        const float width = std::ceil(ink.width + 14 * unit + inset);
        const float height = std::ceil(std::max(ink.height + 8 * unit, inset));
        // Пробуем обе стороны, затем соседние строки. При переполнении скрываем младшую подпись.
        for (int attempt = 0; attempt < 34; ++attempt) {
            const bool left = attempt % 2;
            const int row = ((attempt + 2) / 4) * (attempt % 4 < 2 ? 1 : -1);
            const float gap = (row ? 32 : 14) * unit;
            const float x = point.x + (left ? -gap - width : gap);
            const float y = std::round(point.y - height / 2 + row * 30 * unit);
            const sf::FloatRect area{std::round(x), y, width, height};
            if (x < 8 * unit || x + width > screen.x - 8 * unit || y < 62 * unit || y + height > bottom) continue;
            const sf::FloatRect bounds{area.left - 2 * unit, y - 2 * unit, width + 4 * unit, height + 4 * unit};
            if (std::ranges::any_of(occupied, [&](const auto& box) { return bounds.intersects(box); })) continue;
            occupied.push_back(bounds);
            const bool clickable = interactive && ((observer_mode == ObserverMode::Off && label.beacon) ||
                (observer_mode == ObserverMode::Strategy && label.station));
            if (clickable) beacon_labels.push_back({area, label.beacon, label.station});
            const bool hover = clickable && area.contains(mouse);
            const sf::Vector2f end{area.left + (left ? width : 0), y + height / 2};
            auto tint = label.color;
            tint.a = hover ? 255 : 140;
            const sf::Vertex leader[]{sf::Vertex(point, tint), sf::Vertex(end, tint)};
            window.draw(leader, 2, sf::Lines);
            sf::RectangleShape backdrop({width, height});
            backdrop.setPosition(area.left, y);
            backdrop.setFillColor(sf::Color(5, 9, 17, 222));
            window.draw(backdrop);
            if (icon) draw_object(label.icon, {area.left + 15 * unit, y + height / 2}, 22 * unit);
            const auto ink_color = hover ? sf::Color(255, 190, 101) : label.color;
            draw_text(label.text, area.left + 7 * unit + inset - ink.left, y + (height - ink.height) / 2 - ink.top,
                      label.size, ink_color);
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
        const float marker_radius = draw_globe(system, body);
        if (!marker_radius) continue;
        reserve_marker(center, marker_radius);
        if (!panels_hidden && should_draw_body_label(body, physical_radius)) {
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

    const auto first_deposit = labels.size();
    draw_deposits(system, labels);
    for (auto i = first_deposit; i < labels.size(); ++i)
        reserve_marker(labels[i].position, 3 * ui_scale());

    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        const sf::Vector2f center = world_to_screen(beacon.body.position);
        const bool gated = !beacon.installations.empty();
        const float radius = (gated ? 6.f : 3.f) * ui_scale();
        sf::CircleShape marker(radius, 24);
        marker.setOrigin(radius, radius);
        marker.setPosition(center);
        marker.setFillColor(gated ? sf::Color::Transparent : sf::Color(105, 226, 250));
        if (gated) {
            marker.setOutlineColor({115, 214, 255});
            marker.setOutlineThickness(1.5f * ui_scale());
        }
        window.draw(marker);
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
                labels.push_back({station->name + " №" + std::to_string(port.station), anchor, 13.f * ui_scale(),
                                  sf::Color(145, 235, 255), 95, 0, port.station});
            }
            if (grouped) continue;
        }
        // Даже на общем плане локальные маяки остаются целями маршрута.
        const auto title = observer_mode == ObserverMode::Strategy ? "Маяк №" + std::to_string(beacon.id) : beacon.name;
        labels.push_back({title, center, 13.f * ui_scale(), sf::Color(145, 235, 255),
                          std::max(90, beacon_label_priority(beacon)), beacon.id, 0});
    }

    for (const sim::SpacecraftRead& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(system.id)
            || ship.id != observed_object.value_or(simulation_state.active_spacecraft_id_value())) {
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

// Для миниатюры используем ту же текстуру и пропорции, что и при крупном плане.
bool Application::draw_object(std::string_view name, sf::Vector2f center, float pixels, sf::Color tint) {
    const auto texture = object_textures.find(name);
    if (texture == object_textures.end()) return false;
    const auto size = sf::Vector2f(texture->second.getSize());
    const float scale = pixels / std::max(size.x, size.y);
    sf::Sprite sprite(texture->second);
    sprite.setOrigin(size * .5f);
    sprite.setPosition(center);
    sprite.setScale(scale, scale);
    sprite.setColor(tint);
    window.draw(sprite);
    return true;
}

void Application::draw_deposits(const sim::WorldSystem& system, std::vector<LabelCandidate>& labels) {
    const auto owner = game.civilians().strategy_faction();
    if (!owner) return;
    const auto size = window.getSize();
    const float scale = ui_scale();
    const bool map = strategic_map_visible();
    for (const auto& [id, deposit] : game.discoveries(*owner)) {
        if (deposit.system != system.id || !deposit.remaining) continue;
        const auto* body = sim::find_celestial_body(system, deposit.parent);
        if (!body) continue;
        const auto point = body->body.position + deposit.offset_at(body->mass, simulation_state.time());
        const auto center = world_to_screen(point);
        const bool ice = deposit.mineral == sim::Mineral::Ice;
        const auto icon = ice ? "ice" : "ore";
        const auto color = ice ? sf::Color(145, 190, 255) : sf::Color(249, 179, 100);
        const double extent = 60. + 5. * std::cbrt(double(deposit.remaining));
        const float radius = map ? 3 * scale : std::max(13 * scale, float(extent * camera.zoom * .5));
        if (center.x < -radius || center.y < -radius || center.x > size.x + radius || center.y > size.y + radius)
            continue;
        if (map) {
            labels.push_back({std::string(ice ? "Лёд · " : "Руда · ") + std::to_string(deposit.remaining),
                center, 12 * scale, color, 60, 0, 0, icon});
        } else if (draw_object(icon, center, 2 * radius)) {
            continue;
        }
        sf::CircleShape marker((map ? 3 : 6) * scale, 6);
        marker.setOrigin(marker.getRadius(), marker.getRadius());
        marker.setPosition(center);
        marker.setFillColor(color);
        window.draw(marker);
    }
}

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

    draw_deposits(system, labels);
    const auto scale = ui_scale();
    const auto visible = [&](sf::Vector2f p, float margin) {
        return p.x >= -margin && p.y >= -margin && p.x <= size.x + margin && p.y <= size.y + margin;
    };
    for (const sim::BeaconRead& beacon : system.navigation_beacons) {
        const auto center = world_to_screen(beacon.body.position);
        const auto* parent = sim::find_celestial_body(system, beacon.parent_body_id);
        bool grouped = false;
        for (auto id : beacon.installations) {
            const auto* gate = simulation_state.find_gate(id);
            if (!gate || !parent) continue;
            const auto position = gate->position(beacon.body.position, parent->body.position);
            const float distance = float((position - beacon.body.position).length() * camera.zoom / scale);
            // Пока узел не разделился, приоритет у кольца ворот.
            if (distance < 18) {
                if (grouped) continue;
                grouped = true;
            }
            const auto p = world_to_screen(position);
            const auto radius = std::max(10 * scale, float(gate->diameter() * camera.zoom * .5));
            if (!visible(p, std::max(18 * scale, radius))) continue;
            const auto& graph = simulation_state.route_graph();
            bool storm = false;
            if (const auto* node = graph.find_node_by_beacon(beacon.id)) {
                for (auto link : graph.outgoing_edges(node->id)) {
                    const auto* edge = graph.find_edge(link);
                    if (edge->departure_gate_id == id && simulation_state.warp_weather(*edge).strength > 0) {
                        storm = true;
                        break;
                    }
                }
            }
            const bool galactic = gate->intergalactic;
            const auto signal = gate->integrity <= 0 ? sf::Color(255, 85, 67) :
                storm ? sf::Color(255, 157, 65) : galactic ? sf::Color(182, 149, 255) : sf::Color(115, 214, 255);
            const auto brightness = sf::Uint8(85 + 170 * gate->integrity);
            const float detail = std::clamp((float(gate->diameter() * camera.zoom) / scale - 12) / 10, 0.f, 1.f);
            const bool textured = detail > 0 && draw_object(galactic ? "galactic_gate" : "stellar_gate",
                p, 2 * radius, {brightness, brightness, brightness, sf::Uint8(255 * detail)});
            if (!textured || detail < 1) {
                auto outline = signal;
                if (textured) outline.a = sf::Uint8(255 * (1 - detail));
                sf::CircleShape ring(radius, 48);
                ring.setOrigin(radius, radius);
                ring.setPosition(p);
                ring.setFillColor(sf::Color::Transparent);
                ring.setOutlineColor(outline);
                ring.setOutlineThickness(1.5f * scale);
                window.draw(ring);
            }
            if (storm || gate->integrity < 1)
                draw_light({p.x, p.y - radius * .9f}, 14 * scale, signal);
            if (!panels_hidden && distance >= 30) {
                std::string label = galactic ? "Межгалактические ворота" : "Межзвёздные ворота";
                if (gate->integrity <= 0) label += " · отключены";
                else if (storm) label += " · шторм на маршруте";
                add_label_candidate(labels, label, {p.x + radius + 5 * scale, p.y - 8 * scale},
                    12 * scale, signal, 72);
            }
        }
        const bool hub = is_interstellar_beacon(beacon);
        const double extent = hub ? 54 : 18;
        const float activation_radius = static_cast<float>(beacon.activation_radius * camera.zoom);
        if (!visible(center, std::max(80.f, float(.5 * extent * camera.zoom)))) continue;

        if (!panels_hidden && activation_radius > 8.0f && activation_radius < 8'000.0f) {
            sf::CircleShape activation(activation_radius, 96);

            activation.setOrigin(activation_radius, activation_radius);
            activation.setPosition(center);
            activation.setFillColor(sf::Color(20, 170, 255, 14));
            activation.setOutlineThickness(1.0f);
            activation.setOutlineColor(sf::Color(80, 220, 255, 70));
            window.draw(activation, sf::BlendAdd);
        }

        const float diameter = float(extent * camera.zoom);
        const float marker_radius = std::max(5 * scale, diameter * .5f);
        if (!grouped) {
            const float detail = std::clamp((diameter / scale - 9) / 7, 0.f, 1.f);
            const bool textured = detail > 0 && draw_object(beacon_sprite(beacon), center, diameter,
                {255, 255, 255, sf::Uint8(255 * detail)});
            if (!textured || detail < 1) {
                sf::CircleShape marker(marker_radius, 4);
                marker.setOrigin(marker_radius, marker_radius);
                marker.setPosition(center);
                const auto opacity = textured ? 1 - detail : 1.f;
                marker.setFillColor({20, 165, 215, sf::Uint8(120 * opacity)});
                marker.setOutlineThickness(scale);
                marker.setOutlineColor({145, 245, 255, sf::Uint8(230 * opacity)});
                window.draw(marker);
            }
        }

        if (!panels_hidden && should_draw_beacon_label(beacon, center)) {
            const auto name = grouped ? beacon.name + " · ворота" :
                hub ? system.name + " / Маяк" : beacon.name;
            add_label_candidate(
                labels,
                name,
                {center.x + marker_radius + (grouped ? 22 : 5) * scale, center.y - 8 * scale},
                12.0f * ui_scale(),
                sf::Color(145, 235, 255),
                beacon_label_priority(beacon)
            );
        }
    }

    draw_label_candidates(labels);
}
