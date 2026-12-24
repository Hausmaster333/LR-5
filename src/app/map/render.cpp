#include "app/view_model.hpp"
#include "scenarios/lr5_roles.hpp"
#include "app/application.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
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
    if (route_preview_active() && selected_pending_route < pending_routes.size()) {
        return route_contains_beacon(pending_routes[selected_pending_route], beacon_id);
    }

    if (const sim::Route* route = simulation_state.active_route()) {
        return route_contains_beacon(*route, beacon_id);
    }

    return false;
}

bool Application::beacon_in_any_preview_route(std::uint32_t beacon_id) const {
    for (const sim::Route& route : pending_routes) {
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
    const sim::WorldSystem* beacon_system = simulation_state.find_star_system_for_beacon(beacon.id);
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
    if (pending_target_beacon && *pending_target_beacon == beacon.id) {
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
        return screen_radius >= 1.5f || zoom >= 5.0e-11;
    }

    if (body.type == sim::CelestialBodyType::Satellite) {
        return screen_radius >= 1.5f || zoom >= 1.0e-8;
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

    if (pending_target_beacon && *pending_target_beacon == beacon.id) {
        return true;
    }

    if (beacon_in_selected_route(beacon.id)
        || beacon_in_any_preview_route(beacon.id)
        || beacon_near_active_ship(beacon)) {
        return true;
    }

    const double activation_screen_radius = beacon.activation_radius * zoom;
    return activation_screen_radius >= 10.0 || zoom >= 1.0e-9;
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

// Рисует пояс астероидов как область вокруг родительского тела
void Application::draw_asteroid_belt(const sim::WorldSystem& system, const sim::CelestialRead& belt) {
    if (!belt.parent_body_id || belt.orbit.semi_major_axis <= 0.0) {
        return;
    }

    const sim::CelestialRead* parent = sim::find_celestial_body(
        system,
        *belt.parent_body_id
    );

    if (!parent) {
        return;
    }

    const double half_width = std::max(0.0, belt.radius);
    const double middle_radius = belt.orbit.semi_major_axis;
    const double inner_radius = std::max(0.0, middle_radius - half_width);
    const double outer_radius = middle_radius + half_width;
    const float middle_screen_radius = static_cast<float>(middle_radius * zoom);
    const float inner_screen_radius = static_cast<float>(inner_radius * zoom);
    const float outer_screen_radius = static_cast<float>(outer_radius * zoom);

    if (middle_screen_radius < 3.0f || middle_screen_radius > 25'000.0f) {
        return;
    }

    const sf::Vector2f center = world_to_screen(parent->body.position);
    const std::size_t segments = 256;
    sf::VertexArray area(sf::TriangleStrip, (segments + 1) * 2);
    const sf::Color area_color = body_color(belt.color, 34);

    for (std::size_t index = 0; index <= segments; index++) {
        const double angle = 2.0 * sim::constants::pi
            * static_cast<double>(index) / static_cast<double>(segments);
        const float direction_x = static_cast<float>(std::cos(angle));
        const float direction_y = static_cast<float>(std::sin(angle));

        area[index * 2] = sf::Vertex(
            {center.x + direction_x * outer_screen_radius,
             center.y + direction_y * outer_screen_radius},
            area_color
        );
        area[index * 2 + 1] = sf::Vertex(
            {center.x + direction_x * inner_screen_radius,
             center.y + direction_y * inner_screen_radius},
            area_color
        );
    }

    window.draw(area);

    const auto draw_edge = [&](double radius, sf::Uint8 alpha) {
        const float screen_radius = static_cast<float>(radius * zoom);

        if (screen_radius < 3.0f || screen_radius > 25'000.0f) {
            return;
        }

        sf::CircleShape edge(screen_radius, 256);

        edge.setOrigin(screen_radius, screen_radius);
        edge.setPosition(center);
        edge.setFillColor(sf::Color::Transparent);
        edge.setOutlineThickness(1.0f);
        edge.setOutlineColor(body_color(belt.color, alpha));
        window.draw(edge);
    };

    draw_edge(inner_radius, 70);
    draw_edge(outer_radius, 70);

    if (middle_screen_radius > 80.0f) {
        draw_text(
            "Asteroid belt",
            center.x + middle_screen_radius + 6.0f,
            center.y - 12.0f,
            10.0f * ui_scale(),
            body_color(belt.color, 150)
        );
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

    for (const sim::CelestialRead& body : system.celestial_bodies) {
        if (body.type == sim::CelestialBodyType::AsteroidBelt) {
            draw_asteroid_belt(system, body);
        } else if (!view_has_decoration() || presentation.gravity_control != body.id) {
            draw_body_orbit(system, body);
        }
    }

    for (const sim::CelestialRead& body : system.celestial_bodies) {
        if (body.type == sim::CelestialBodyType::AsteroidBelt) {
            continue;
        }

        const sf::Vector2f center = world_to_screen(body.body.position);
        const float cull_margin = 120.0f * ui_scale();

        if (center.x < -cull_margin || center.y < -cull_margin
            || center.x > size.x + cull_margin || center.y > size.y + cull_margin) {
            continue;
        }

        const bool star = body.type == sim::CelestialBodyType::Star;
        const bool planet = body.type == sim::CelestialBodyType::Planet;
        const float physical_radius = static_cast<float>(body.radius * zoom);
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

    const double orbit_screen_radius = body.orbit.semi_major_axis * zoom;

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

bool Application::route_has_edge(
    const sim::Route& route,
    std::uint32_t from_beacon_id,
    std::uint32_t to_beacon_id
) const {
    for (std::size_t index = 1; index < route.beacon_ids.size(); index++) {
        if (route.beacon_ids[index - 1] == from_beacon_id
            && route.beacon_ids[index] == to_beacon_id) {
            return true;
        }
    }

    return false;
}

std::string Application::beacon_short_name(std::uint32_t beacon_id) const {
    const sim::BeaconRead* beacon = simulation_state.find_beacon(beacon_id);

    if (!beacon) {
        return "?";
    }

    if (const auto label = presentation.beacon_labels.find(beacon_id); label != presentation.beacon_labels.end()) {
        return label->second;
    }
    const auto label = session_beacon_labels.find(beacon_id);
    return label == session_beacon_labels.end() ? beacon->name : label->second;
}

std::string Application::route_path_text(const sim::Route& route) const {
    std::string result;

    for (std::size_t index = 0; index < route.beacon_ids.size(); index++) {
        if (index > 0) {
            result += " > ";
        }

        result += beacon_short_name(route.beacon_ids[index]);
    }

    return result;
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
        center.x + static_cast<float>((point.x - camera.position.x) * zoom),
        center.y - static_cast<float>((point.y - camera.position.y) * zoom)
    };
}

sim::Vec2 Application::screen_to_interstellar(sf::Vector2i point) const {
    const sf::Vector2f center = screen_center();
    return {
        camera.position.x + (point.x - center.x) / zoom,
        camera.position.y - (point.y - center.y) / zoom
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

    for (const sim::RouteEdge& edge : graph.edges()) {
        if (!navigation_links_layer && !(game.frontier() && observer_mode == ObserverMode::Strategy)) continue;
        if (edge.type != sim::RouteEdgeType::Intergalactic
            || edge.from_node_id > edge.to_node_id) {
            continue;
        }

        const sim::RouteNode* from_node = graph.find_node(edge.from_node_id);
        const sim::RouteNode* to_node = graph.find_node(edge.to_node_id);

        if (!from_node || !to_node) {
            continue;
        }

        const sim::WorldGalaxy* from_galaxy = simulation_state.map_galaxy_for_beacon(
            from_node->beacon_id
        );
        const sim::WorldGalaxy* to_galaxy = simulation_state.map_galaxy_for_beacon(
            to_node->beacon_id
        );

        if (!from_galaxy || !to_galaxy || from_galaxy->id == to_galaxy->id) {
            continue;
        }

        const sf::Color color(163, 169, 159, 66);
        const sf::Vector2f from = interstellar_to_screen(from_galaxy->universe_position_ly);
        const sf::Vector2f to = interstellar_to_screen(to_galaxy->universe_position_ly);
        const sf::Vertex line[]{sf::Vertex(from, color), sf::Vertex(to, color)};

        window.draw(line, 2, sf::Lines);

        if (game.frontier() && (observer_mode == ObserverMode::Strategy ||
            std::hypot(to.x - from.x, to.y - from.y) < 145 * ui_scale())) continue;
        const sf::Vector2f middle{(from.x + to.x) * 0.5f, (from.y + to.y) * 0.5f};
        draw_text(
            fixed(edge.distance_light_years / 1.0e6, 2) + " Mly",
            middle.x + 8.0f,
            middle.y - 16.0f,
            10.0f * ui_scale(),
            sf::Color(130, 220, 255, 185)
        );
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
            {center.x + radius + 7.0f, center.y - radius - 4.0f},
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
    const bool overview = game.frontier() && zoom < galaxy_map_zoom(galaxy) *
        (observer_mode == ObserverMode::Strategy ? 3.0 : 1.25);
    const sim::NavigationNetwork& graph = simulation_state.route_graph();

    for (const sim::RouteEdge& edge : graph.edges()) {
        if (!navigation_links_layer && !(game.frontier() && observer_mode == ObserverMode::Strategy)) continue;
        if (edge.type != sim::RouteEdgeType::Interstellar
            || edge.from_node_id > edge.to_node_id) {
            continue;
        }

        const sim::RouteNode* from_node = graph.find_node(edge.from_node_id);
        const sim::RouteNode* to_node = graph.find_node(edge.to_node_id);

        if (!from_node || !to_node) {
            continue;
        }

        const sim::WorldSystem* from_system = simulation_state.find_star_system_for_beacon(
            from_node->beacon_id
        );
        const sim::WorldSystem* to_system = simulation_state.find_star_system_for_beacon(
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

        const sf::Color color(163, 169, 159, 66);
        const sf::Vector2f from = interstellar_to_screen(from_system->interstellar_position_ly);
        const sf::Vector2f to = interstellar_to_screen(to_system->interstellar_position_ly);
        const sf::Vertex line[]{sf::Vertex(from, color), sf::Vertex(to, color)};

        window.draw(line, 2, sf::Lines);

        if (game.frontier() && (observer_mode == ObserverMode::Strategy ||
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

    std::vector<LabelCandidate> labels;

    for (const sim::WorldSystem& system : galaxy.star_systems) {
        const sf::Vector2f center = interstellar_to_screen(system.interstellar_position_ly);
        const bool active = system.id == simulation_state.active_star_system_id_value();
        const auto* port = interstellar_beacon_for_system(system);
        const bool settled = game.frontier() && port && game.agents()->depots().contains(port->id);
        const bool deficit = settled && game.agents()->depots().at(port->id).shortage();
        const float radius = (active ? 8.0f : settled ? 5.0f : game.frontier() ? 2.0f : 7.0f) * ui_scale();

        sf::CircleShape marker(radius, 48);

        marker.setOrigin(radius, radius);
        marker.setPosition(center);
        marker.setFillColor(active ? sf::Color(120, 255, 170, 230)
                                   : sf::Color(235, 135, 95, 210));
        marker.setOutlineThickness(1.5f);
        marker.setOutlineColor(active ? sf::Color(170, 255, 200)
                                      : sf::Color(255, 185, 135));
        if (game.frontier()) {
            const auto color = active ? sf::Color(255, 242, 207) : deficit ? sf::Color(235, 169, 91)
                : settled ? sf::Color(125, 212, 196) : sf::Color(125, 137, 151);
            marker.setFillColor(color);
            marker.setOutlineColor({color.r, color.g, color.b, 58});
            marker.setOutlineThickness(settled ? 4.0f : 1.0f);
        }
        window.draw(marker, sf::BlendAdd);
        if (overview && !settled && !active) continue;

        add_label_candidate(
            labels,
            system.name,
            {center.x + radius + 6.0f, center.y - radius - 4.0f},
            12.0f * ui_scale(),
            game.frontier() ? sf::Color(219, 219, 209) : active ? sf::Color(155, 255, 190) : sf::Color(255, 175, 130),
            active ? 120 : 90
        );

        const sim::BeaconRead* beacon = interstellar_beacon_for_system(system);

        if (beacon && (beacon_in_selected_route(beacon->id)
            || beacon_in_any_preview_route(beacon->id)
            || (pending_target_beacon && *pending_target_beacon == beacon->id))) {
            add_label_candidate(
                labels,
                "interstellar beacon",
                {center.x + radius + 6.0f, center.y + radius + 8.0f},
                10.0f * ui_scale(),
                sf::Color(222, 222, 209),
                110
            );
        }
    }

    if (game.frontier() && observer_mode == ObserverMode::Strategy) {
        for (const auto& vessel : simulation_state.spacecrafts()) {
            const auto& warp = vessel.warp_drive;
            const auto next = warp.execution.current_route_index + 1;
            if (warp.execution.state != sim::WarpState::Transit || next >= warp.execution.route.beacon_ids.size()) continue;
            const auto* source = simulation_state.find_star_system_for_beacon(warp.execution.route.beacon_ids[next - 1]);
            const auto* destination = simulation_state.find_star_system_for_beacon(warp.execution.route.beacon_ids[next]);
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
void Application::draw_system_map() {
    const sim::WorldSystem* map_system = strategic_system();

    if (!map_system) {
        return;
    }

    const sim::WorldSystem& system = *map_system;
    const sim::NavigationNetwork& graph = simulation_state.route_graph();
    std::vector<LabelCandidate> labels;

    for (const sim::CelestialRead& body : system.celestial_bodies) {
        if (body.type == sim::CelestialBodyType::AsteroidBelt) {
            draw_asteroid_belt(system, body);
        } else {
            draw_body_orbit(system, body);
        }
    }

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
            (beacon.body.position - parent->body.position).length() * zoom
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
        if (!navigation_links_layer && !(game.frontier() && observer_mode == ObserverMode::Strategy)) continue;
        if (edge.from_node_id > edge.to_node_id) {
            continue;
        }

        const sim::RouteNode* from_node = graph.find_node(edge.from_node_id);
        const sim::RouteNode* to_node = graph.find_node(edge.to_node_id);

        if (!from_node || !to_node) {
            continue;
        }

        const sim::WorldSystem* from_system = simulation_state.find_star_system_for_beacon(
            from_node->beacon_id
        );
        const sim::WorldSystem* to_system = simulation_state.find_star_system_for_beacon(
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

        const sf::Color color(163, 169, 159, 66);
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

        if (body.type == sim::CelestialBodyType::AsteroidBelt) {
            continue;
        }

        const float physical_radius = static_cast<float>(body.radius * zoom);
        const float marker_radius = std::max(
            body.type == sim::CelestialBodyType::Star ? 7.0f : 3.0f,
            std::min(physical_radius, body.type == sim::CelestialBodyType::Star ? 26.0f : 12.0f)
        );
        sf::CircleShape marker(marker_radius, 48);

        marker.setOrigin(marker_radius, marker_radius);
        marker.setPosition(center);
        marker.setFillColor(body_color(body.color));
        window.draw(marker);

        if (should_draw_body_label(body, physical_radius)) {
            add_label_candidate(
                labels,
                body.name,
                {center.x + marker_radius + 4.0f, center.y - marker_radius - 3.0f},
                11.0f * ui_scale(),
                body_color(body.color),
                body_label_priority(body)
            );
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

        if (should_draw_beacon_label(beacon, center)) {
            add_label_candidate(
                labels,
                beacon.name,
                {center.x + radius + 4.0f, center.y + radius},
                10.0f * ui_scale(),
                sf::Color(145, 235, 255),
                beacon_label_priority(beacon)
            );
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
    }

    draw_label_candidates(labels);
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
        const float activation_radius = static_cast<float>(beacon.activation_radius * zoom);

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
            add_label_candidate(
                labels,
                beacon.name,
                {center.x + marker_radius + 5.0f, center.y - marker_radius},
                12.0f * ui_scale(),
                sf::Color(145, 235, 255),
                beacon_label_priority(beacon)
            );
        }
    }

    draw_label_candidates(labels);
}
