#include "sim/agents/agent_simulation.hpp"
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

// Рисует один кадр
void Application::render() {
    // Сначала рисуем мир от дальних объектов к ближним
    window.clear(sf::Color(4, 7, 16));
    draw_stars();

    const bool show_strategic_map = strategic_map_visible();
    const bool solar_local = active_system_is_solar();

    if (show_strategic_map) {
        draw_strategic_map();
        draw_route_focus();
    } else {
        draw_celestial_bodies();
        if (solar_local) {
            draw_saturn_local_details();
        }
        if (tactical_beacons_visible()) {
            draw_navigation_beacons();
        }
    }

    if (!show_strategic_map) {
        draw_stations();

        draw_asteroids();
        draw_missiles();
        draw_projectiles();
        draw_effect_particles();
        draw_warp_effects();
        draw_spacecrafts();
        draw_lock_range();
    }

    if (diagnostics_visible && !show_strategic_map) {
        draw_debug_world_overlay();
    }
    // Лабораторные подробности вызываются отдельно от игрового слоя.
    if (observer_mode != ObserverMode::Off) {
        draw_observer_ui();
    } else if (show_strategic_map) {
        draw_navigation_ui();
    } else if (diagnostics_visible || help_visible) {
        draw_radar();
        draw_hud();
        draw_missile_panel();
    } else {
        draw_pilot_ui();
    }
    if (observer_mode == ObserverMode::Off) draw_route_preview_panel();
    window.display();
}

void Application::draw_civilian_inspector() {
    if (!civilian_agents || !font_loaded) return;
    const auto ship = simulation_state.active_spacecraft_id_value();
    const auto record = civilian_agents->inspection(ship);
    if (!record) return;
    const auto role = record->role == agents::Role::Cargo ? "грузовой" : "разведчик";
    const auto owner = record->owner == agents::Controller::Player ? "игрок" : "агент";
    const auto state = civilian_agents->complete(ship) ? "задача выполнена" :
        record->goal_status == agents::GoalStatus::SafeWait ? "безопасное ожидание" : "задача не завершена";
    const auto detail = [&]() -> const char* {
        switch (record->refusal) {
            case sim::WarpIssue::GateClosed: return "Переход закрыт";
            case sim::WarpIssue::AccessDenied: return "Нет допуска";
            case sim::WarpIssue::InsufficientResources: return "Недостаточно ресурсов";
            case sim::WarpIssue::DepartureChanged: return "Маяк вне зоны";
            case sim::WarpIssue::NoFeasibleRoute: return "Условия маршрута изменились";
            default: break;
        }
        if (!record->action) return "нет активного действия";
        switch (*record->action) {
            case agents::ActionKind::Travel: return "перелёт / подлёт";
            case agents::ActionKind::Approach: return "Подлёт";
            case agents::ActionKind::Dock: return "очередь / стыковка";
            case agents::ActionKind::Refuel: return "заправка";
            case agents::ActionKind::Repair: return "ремонт";
            case agents::ActionKind::Undock: return "отстыковка";
            case agents::ActionKind::Load: return "приём груза";
            case agents::ActionKind::Deliver: return "выдача груза";
            case agents::ActionKind::Survey: return "разведка";
        }
        return "нет активного действия";
    }();
    const auto outcome = [&]() -> const char* {
        if (!record->last_plan) return "нет результата поиска";
        switch (*record->last_plan) {
            case search::SearchStatus::Found: return "план найден";
            case search::SearchStatus::NoPath: return "в проверенных вариантах пути нет";
            case search::SearchStatus::BudgetExceeded: return "лимит поиска";
            case search::SearchStatus::CostLimitReached: return "кандидаты не прошли проверку ресурсов";
            case search::SearchStatus::InvalidQuery: return "неверный запрос";
            case search::SearchStatus::InvalidCost: return "неверная стоимость";
        }
        return "нет результата поиска";
    }();
    const auto scale = ui_scale();
    const auto y = std::max(0.0f, static_cast<float>(window.getSize().y) - 83.0f * scale);
    draw_panel(8.0f * scale, y, 480.0f * scale, 78.0f * scale, sf::Color(10, 23, 38, 220));
    draw_text("ShipId " + std::to_string(ship) + " · " + role + " · " + owner + " · " + state,
        14.0f * scale, y + 3.0f * scale, 13.0f * scale, sf::Color::White);
    draw_text((record->goal ? "Цель " + std::to_string(*record->goal) : "Цель не выбрана")
        + " · " + outcome, 14.0f * scale, y + 21.0f * scale, 12.0f * scale, sf::Color(140, 212, 240));
    draw_text(std::string(detail) + " · контактов " + std::to_string(record->contacts),
        14.0f * scale, y + 39.0f * scale, 12.0f * scale, sf::Color(140, 212, 240));
    draw_text("Tab: наблюдение · F8: передача управления",
        14.0f * scale, y + 57.0f * scale, 12.0f * scale, sf::Color(140, 212, 240));
}

// Рисует звездный фон
void Application::draw_stars() {
    const sf::Vector2u size = window.getSize();
    for (const auto& star : stars) {
        sf::CircleShape shape(star.brightness > 0.8f ? 1.15f : 0.65f);
        shape.setPosition(star.x * size.x, star.y * size.y);
        const sf::Uint8 light = static_cast<sf::Uint8>(120 + star.brightness * 135);
        shape.setFillColor(sf::Color(light, light, std::min(255, light + 12)));
        window.draw(shape);
    }
}

// Рисует только локальные детали Сатурна: кольцо A и орбиту Пана
void Application::draw_saturn_local_details() {
    const sim::StarSystem* viewed_system = simulation_state.find_star_system(
        camera.viewed_system_id
    );

    if (!viewed_system) {
        return;
    }

    const sim::StarSystem& system = *viewed_system;
    const auto saturn = std::find_if(
        system.celestial_bodies.begin(),
        system.celestial_bodies.end(),
        [this](const sim::CelestialBody& body) {
            return presentation.ring_body == body.id;
        }
    );

    if (saturn == system.celestial_bodies.end()) {
        return;
    }

    const sf::Vector2f center = world_to_screen(saturn->body.position);
    const float radius = static_cast<float>((sim::constants::a_ring_inner_radius
        + sim::constants::a_ring_outer_radius) * 0.5 * zoom);
    const float thickness = static_cast<float>((sim::constants::a_ring_outer_radius
        - sim::constants::a_ring_inner_radius) * 0.5 * zoom);
    if (radius > 8.0f && radius < 12'000.0f) {
        sf::CircleShape ring(radius, 256);
        ring.setOrigin(radius, radius);
        ring.setPosition(center);
        ring.setFillColor(sf::Color::Transparent);
        ring.setOutlineThickness(std::max(1.0f, thickness));
        ring.setOutlineColor(sf::Color(145, 134, 112, 100));
        window.draw(ring);
    }

    const float pan_orbit_radius = static_cast<float>(
        sim::constants::pan_orbital_radius * zoom
    );

    if (pan_orbit_radius > 8.0f && pan_orbit_radius < 12'000.0f) {
        sf::CircleShape orbit(pan_orbit_radius, 320);
        orbit.setOrigin(pan_orbit_radius, pan_orbit_radius);
        orbit.setPosition(center);
        orbit.setFillColor(sf::Color::Transparent);
        orbit.setOutlineThickness(1.0f);
        orbit.setOutlineColor(sf::Color(95, 150, 195, 95));
        window.draw(orbit);
    }
}

// Переводит цвет симуляции в цвет SFML
sf::Color Application::body_color(const sim::RgbColor& color, sf::Uint8 alpha) const {
    return sf::Color(color.red, color.green, color.blue, alpha);
}

// Рисует направленный эффект текущего варп-прыжка
void Application::draw_warp_effects() {
    // Полёт пилота показывается в координатах окна, а не в последней сцене.
    const auto& pilot = simulation_state.active_spacecraft();
    if (pilot.warp_drive.state == sim::WarpState::Transit && observer_mode == ObserverMode::Off &&
        camera.mode == CameraMode::FollowShip) {
        const auto center = screen_center();
        const auto fraction = static_cast<float>(pilot.warp_drive.transit_progress_at(simulation_state.tick()));
        const sf::Vertex streaks[]{
            sf::Vertex({center.x - 78.0f, center.y + 13.0f}, sf::Color(220, 217, 204, 100)),
            sf::Vertex({center.x - 78.0f + 156.0f * fraction, center.y + 13.0f}, sf::Color(238, 233, 218))
        };
        window.draw(streaks, 2, sf::Lines);
    }
    for (const sim::Spacecraft& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(camera.viewed_system_id)) {
            continue;
        }

        if (!ship.warp_drive.active()) {
            continue;
        }

        const sim::WarpDrive& warp = ship.warp_drive;
        const double duration = warp.state == sim::WarpState::Preparing
            ? warp.preparation_duration
            : warp.state == sim::WarpState::Opening
                ? warp.opening_duration
                : warp.state == sim::WarpState::Transit
                    ? warp.transit_duration
                    : warp.state == sim::WarpState::Exiting
                        ? warp.exit_duration
                        : warp.cooldown_duration;
        const double progress = sim::clamp(warp.elapsed_seconds(simulation_state.tick()) / std::max(duration, 1e-6), 0.0, 1.0);
        const sf::Vector2f center = world_to_screen(ship.body.position);
        const sim::Vec2 forward = sim::rotated({1.0, 0.0}, ship.body.angle);
        const sim::Vec2 side = sim::perpendicular(forward);
        const sim::Vec2 nose = ship.body.position + forward * (ship.length * 0.58);
        const sim::Vec2 stern = ship.body.position - forward * (ship.length * 0.48);
        const double pulse = 0.5 + 0.5 * std::sin(visual_time * 18.0);
        const double length_factor = warp.state == sim::WarpState::Preparing ? 0.45 + 0.35 * progress
            : warp.state == sim::WarpState::Opening ? 0.8 + 1.2 * progress
            : warp.state == sim::WarpState::Transit ? 2.4
            : warp.state == sim::WarpState::Exiting ? 1.7 * (1.0 - progress)
            : 0.7 * (1.0 - progress);
        const double effect_length = ship.length * length_factor;
        const double effect_width = ship.width * (0.35 + 0.25 * pulse);

        auto draw_energy_line = [&](const sim::Vec2& start,
                                    const sim::Vec2& end,
                                    sf::Color color) {
            const sf::Vertex line[]{
                sf::Vertex(world_to_screen(start), color),
                sf::Vertex(world_to_screen(end), sf::Color(color.r, color.g, color.b, 25))
            };

            window.draw(line, 2, sf::Lines, sf::BlendAdd);
        };

        if (warp.state == sim::WarpState::Preparing) {
            for (int index = -2; index <= 2; index++) {
                const double offset = static_cast<double>(index) * ship.width * 0.16;
                const sim::Vec2 start = stern + side * offset;
                const sim::Vec2 end = ship.body.position + side * offset
                    + forward * (ship.length * (0.15 + 0.25 * progress));

                draw_energy_line(start, end, sf::Color(70, 225, 255, 95));
            }
        }

        if (warp.state == sim::WarpState::Opening
            || warp.state == sim::WarpState::Transit) {
            sf::ConvexShape lens(4);

            lens.setPoint(0, world_to_screen(nose + forward * effect_length));
            lens.setPoint(1, world_to_screen(nose + side * effect_width));
            lens.setPoint(2, world_to_screen(nose - forward * (ship.length * 0.12)));
            lens.setPoint(3, world_to_screen(nose - side * effect_width));
            lens.setFillColor(sf::Color(50, 210, 255, warp.state == sim::WarpState::Transit ? 75 : 45));
            lens.setOutlineThickness(1.0f);
            lens.setOutlineColor(sf::Color(130, 245, 255, 150));
            window.draw(lens, sf::BlendAdd);
        }

        if (warp.state == sim::WarpState::Transit
            || warp.state == sim::WarpState::Exiting
            || warp.state == sim::WarpState::Cooldown) {
            for (int index = -3; index <= 3; index++) {
                const double offset = static_cast<double>(index) * ship.width * 0.12;
                const sim::Vec2 start = stern + side * offset - forward * (effect_length * 0.65);
                const sim::Vec2 end = nose + side * offset + forward * (effect_length * 0.45);

                draw_energy_line(start, end, sf::Color(95, 235, 255, 145));
            }
        }

        if (warp.current_route_index + 1 < warp.route.beacon_ids.size()) {
            const sim::NavigationBeacon* target = simulation_state.find_beacon(
                warp.route.beacon_ids[warp.current_route_index + 1]
            );

            if (target) {
                const sf::Vertex line[]{
                    sf::Vertex(center, sf::Color(60, 210, 255, 80)),
                    sf::Vertex(world_to_screen(target->body.position), sf::Color(60, 210, 255, 25))
                };
                window.draw(line, 2, sf::Lines, sf::BlendAdd);
            }
        }
    }
}

// Рисует спрайт или запасной корпус
void Application::draw_texture_sprite(const sf::Texture& texture, bool loaded, const sim::Vec2& position,
                       double angle, double length, double width, sf::Color fallback,
                       bool preserve_aspect,
                       sf::Color tint) {
    const sf::Vector2f center = world_to_screen(position);
    if (loaded && length * zoom >= 8.0) {
        sf::Sprite sprite(texture);
        const sf::Vector2u size = texture.getSize();
        sprite.setOrigin(size.x * 0.5f, size.y * 0.5f);
        sprite.setPosition(center);
        const float scale_x = static_cast<float>(length * zoom / size.x);
        const float scale_y = static_cast<float>(width * zoom / size.y);
        if (preserve_aspect) {
            const float uniform_scale = std::min(scale_x, scale_y);
            sprite.setScale(uniform_scale, uniform_scale);
        } else {
            sprite.setScale(scale_x, scale_y);
        }
        sprite.setRotation(static_cast<float>(-angle * 180.0 / sim::constants::pi));
        sprite.setColor(tint);
        window.draw(sprite);
    } else {
        sf::ConvexShape shape(6);
        const std::array<sim::Vec2, 6> points{{
            {length * 0.5, 0.0}, {length * 0.1, width * 0.5},
            {-length * 0.5, width * 0.38}, {-length * 0.45, 0.0},
            {-length * 0.5, -width * 0.38}, {length * 0.1, -width * 0.5}
        }};
        for (std::size_t i = 0; i < points.size(); ++i) {
            shape.setPoint(i, world_to_screen(position + sim::rotated(points[i], angle)));
        }
        shape.setFillColor(fallback);
        shape.setOutlineThickness(1.0f);
        shape.setOutlineColor(sf::Color(190, 215, 225));
        window.draw(shape);
    }
}

// Рисует станцию, щит и порты
void Application::draw_stations() {
    for (const sim::OrbitalStation& station : simulation_state.stations()) {
        if (station.current_system_id != camera.viewed_system_id) {
            continue;
        }

    const sim::Vec2 structural_origin = station.structural_origin();
    const sf::Vector2f center = world_to_screen(structural_origin);
    // Щит виден только при разумном экранном размере
    const float shield = static_cast<float>(station.shield_radius * zoom);
    if (shield > 4.0f && shield < 20'000.0f) {
        sf::CircleShape field(shield, 180);
        field.setOrigin(shield, shield);
        field.setPosition(center);
        field.setFillColor(sf::Color(25, 110, 205, 9));
        field.setOutlineThickness(1.2f);
        field.setOutlineColor(sf::Color(70, 185, 255, 90));
        window.draw(field, sf::BlendAdd);
        for (int i = 0; i < 5; ++i) {
            const float angle = static_cast<float>(visual_time * 0.32 + i * 1.256);
            const sf::Vector2f point(center.x + std::cos(angle) * shield,
                                     center.y + std::sin(angle) * shield);
            sf::CircleShape spark(2.0f);
            spark.setOrigin(spark.getRadius(), spark.getRadius());
            spark.setPosition(point);
            spark.setFillColor(sf::Color(80, 210, 255, 145));
            window.draw(spark, sf::BlendAdd);
        }
    }
    // Корпус станции рисуется поверх поля
    const sf::Texture* texture = &station_texture;
    bool texture_loaded = presentation.lr5_demonstrations && station.id == scenarios::lr5_solar_station && station_loaded;
    sf::Color fallback(75, 86, 99);

    if (presentation.lr5_demonstrations && station.id == scenarios::lr5_trappist_station) {
        texture = &trappist_station_texture;
        texture_loaded = trappist_station_loaded;
        fallback = sf::Color(85, 105, 118);
    } else if (presentation.lr5_demonstrations && station.id == scenarios::lr5_andromeda_station) {
        texture = &andromeda_station_texture;
        texture_loaded = andromeda_station_loaded;
        fallback = sf::Color(72, 82, 110);
    }

    draw_texture_sprite(*texture, texture_loaded, structural_origin,
                      station.body.angle, station.width, station.height,
                      fallback, true);

    // Порты показывают занятость и готовность к стыковке
    const sim::DockingSolution solution = simulation_state.docking_solution();
    for (const auto& port : station.ports) {
        const sf::Vector2f point = world_to_screen(station.world_point(port.local_position));
        const sim::Vec2 world_normal = station.world_direction(port.outward_normal);
        const sf::Vector2f end = world_to_screen(station.world_point(port.local_position)
            + world_normal * 35.0);
        sf::Color color = port.occupied_ship ? sf::Color(255, 165, 60) : sf::Color(90, 220, 180);
        if (solution.has_port
            && solution.station_id == station.id
            && solution.port_id == port.id) {
            color = solution.can_dock ? sf::Color(80, 255, 120) : sf::Color(255, 225, 75);
        }
        sf::CircleShape marker(std::max(2.0f, static_cast<float>(8.0 * zoom)), 20);
        marker.setOrigin(marker.getRadius(), marker.getRadius());
        marker.setPosition(point);
        marker.setFillColor(sf::Color::Transparent);
        marker.setOutlineThickness(1.2f);
        marker.setOutlineColor(color);
        window.draw(marker);
        const sf::Vertex line[]{sf::Vertex(point, color), sf::Vertex(end, color)};
        window.draw(line, 2, sf::Lines);
    }
    }
}

// Рисует крест в мировой точке
void Application::draw_debug_cross(
    const sim::Vec2& position,
    sf::Color color,
    float half_size
) {
    const sf::Vector2f center = world_to_screen(position);
    const sf::Vertex horizontal[]{
        sf::Vertex({center.x - half_size, center.y}, color),
        sf::Vertex({center.x + half_size, center.y}, color)
    };
    const sf::Vertex vertical[]{
        sf::Vertex({center.x, center.y - half_size}, color),
        sf::Vertex({center.x, center.y + half_size}, color)
    };

    window.draw(horizontal, 2, sf::Lines);
    window.draw(vertical, 2, sf::Lines);
}

// Рисует окружность коллайдера F1
void Application::draw_debug_circle(
    const sim::Vec2& position,
    double world_radius,
    sf::Color color
) {
    const sf::Vector2f center = world_to_screen(position);
    const float radius = static_cast<float>(world_radius * zoom);
    const sf::Vector2u size = window.getSize();

    if (center.x + radius < 0.0f || center.y + radius < 0.0f
        || center.x - radius > size.x || center.y - radius > size.y) {
        return;
    }

    if (radius < 1.5f) {
        draw_debug_cross(position, color, 3.0f);
        return;
    }

    if (radius > 20'000.0f) {
        return;
    }

    sf::CircleShape outline(radius, 72);
    outline.setOrigin(radius, radius);
    outline.setPosition(center);
    outline.setFillColor(sf::Color::Transparent);
    outline.setOutlineThickness(1.0f);
    outline.setOutlineColor(color);
    window.draw(outline);
}

// Рисует порты и доковые коридоры F1
void Application::draw_debug_docking_corridors() {
    for (const sim::OrbitalStation& station : simulation_state.stations()) {
        if (station.current_system_id != camera.viewed_system_id) {
            continue;
        }

    for (const sim::DockingPort& port : station.ports) {
        const sim::Vec2 inner = station.world_point(port.local_position)
            - station.world_direction(port.outward_normal) * 5.0;
        const sim::Vec2 normal = station.world_direction(port.outward_normal);
        const sim::Vec2 tangent = sim::perpendicular(normal);
        const sim::Vec2 outer = station.world_point(port.local_position)
            + normal * port.corridor_length;
        sf::ConvexShape corridor(4);

        corridor.setPoint(0, world_to_screen(inner + tangent * port.corridor_half_width));
        corridor.setPoint(1, world_to_screen(outer + tangent * port.corridor_half_width));
        corridor.setPoint(2, world_to_screen(outer - tangent * port.corridor_half_width));
        corridor.setPoint(3, world_to_screen(inner - tangent * port.corridor_half_width));
        corridor.setFillColor(sf::Color(45, 220, 130, 18));
        corridor.setOutlineThickness(1.0f);
        corridor.setOutlineColor(sf::Color(65, 235, 145, 150));
        window.draw(corridor);

        const sim::Vec2 port_position = station.world_point(port.local_position);
        const sim::Vec2 normal_end = port_position + normal * 35.0;
        const sf::Vertex normal_line[]{
            sf::Vertex(world_to_screen(port_position), sf::Color(100, 255, 170)),
            sf::Vertex(world_to_screen(normal_end), sf::Color(100, 255, 170))
        };

        window.draw(normal_line, 2, sf::Lines);
        draw_debug_cross(port_position, sf::Color(100, 255, 170), 4.0f);

        const sf::Vector2f label = world_to_screen(outer + normal * 12.0);
        draw_text(
            port.name + " #" + std::to_string(port.id),
            label.x,
            label.y,
            11.0f * ui_scale(),
            port.occupied_ship
                ? sf::Color(255, 175, 75)
                : sf::Color(105, 245, 165)
        );
    }
    }
}

// Рисует диагностику станции
void Application::draw_debug_station_geometry() {
    for (const sim::OrbitalStation& station : simulation_state.stations()) {
        if (station.current_system_id != camera.viewed_system_id) {
            continue;
        }

    for (const sim::StationCollider& collider : station.colliders) {
        draw_debug_circle(
            station.world_point(collider.local_center),
            collider.radius,
            sf::Color(255, 155, 55, 210)
        );
    }

    draw_debug_circle(
        station.structural_origin(),
        station.shield_radius,
        sf::Color(70, 175, 255, 175)
    );
    draw_debug_cross(
        station.body.position,
        sf::Color(255, 80, 80),
        7.0f
    );
    draw_debug_cross(
        station.structural_origin(),
        sf::Color(245, 245, 245),
        6.0f
    );
    }

    draw_debug_docking_corridors();
}

// Рисует коллайдеры объектов
void Application::draw_debug_entity_colliders() {
    const std::uint32_t system_id = camera.viewed_system_id;

    for (const sim::Spacecraft& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(system_id)) {
            continue;
        }

        for (const sim::CircleCollider& collider : ship.colliders) {
            draw_debug_circle(
                ship.body.position + sim::rotated(
                    collider.local_center,
                    ship.body.angle
                ),
                collider.radius,
                sf::Color(65, 220, 255, 220)
            );
        }

        draw_debug_cross(ship.body.position, sf::Color(80, 235, 255), 5.0f);
    }

    for (const sim::Asteroid& asteroid : simulation_state.asteroids()) {
        if (asteroid.current_system_id != system_id) {
            continue;
        }

        const sf::Color color = asteroid.motion == sim::AsteroidMotion::Static
            ? sf::Color(185, 195, 195, 210)
            : asteroid.motion == sim::AsteroidMotion::Inertial
                ? sf::Color(255, 190, 85, 210)
                : sf::Color(90, 185, 255, 210);

        draw_debug_circle(asteroid.body.position, asteroid.radius, color);
    }

    for (const sim::Missile& missile : simulation_state.missiles()) {
        if (missile.current_system_id != system_id) {
            continue;
        }

        draw_debug_circle(
            missile.body.position,
            missile.collision_radius,
            sf::Color(255, 70, 210, 230)
        );
    }

    for (const sim::Projectile& projectile : simulation_state.projectiles()) {
        if (projectile.current_system_id != system_id) {
            continue;
        }

        draw_debug_circle(
            projectile.body.position,
            projectile.radius,
            sf::Color(245, 245, 245, 230)
        );
    }
}

// Рисует стрелку физического вектора
void Application::draw_debug_arrow(
    const sim::Vec2& origin,
    const sim::Vec2& vector,
    float maximum_length,
    sf::Color color,
    const std::string& label
) {
    const double magnitude = vector.length();

    if (magnitude <= 1e-9) {
        return;
    }

    const sf::Vector2f start = world_to_screen(origin);
    const sim::Vec2 direction = vector / magnitude;
    const float length = std::min(
        maximum_length,
        24.0f + 21.0f * static_cast<float>(std::log10(1.0 + magnitude))
    );
    const sf::Vector2f screen_direction{
        static_cast<float>(direction.x),
        static_cast<float>(-direction.y)
    };
    const sf::Vector2f end{
        start.x + screen_direction.x * length,
        start.y + screen_direction.y * length
    };
    const sf::Vector2f side{-screen_direction.y, screen_direction.x};
    const sf::Vertex shaft[]{sf::Vertex(start, color), sf::Vertex(end, color)};
    sf::ConvexShape head(3);

    window.draw(shaft, 2, sf::Lines);
    head.setPoint(0, end);
    head.setPoint(1, {
        end.x - screen_direction.x * 10.0f + side.x * 5.0f,
        end.y - screen_direction.y * 10.0f + side.y * 5.0f
    });
    head.setPoint(2, {
        end.x - screen_direction.x * 10.0f - side.x * 5.0f,
        end.y - screen_direction.y * 10.0f - side.y * 5.0f
    });
    head.setFillColor(color);
    window.draw(head);
    draw_text(
        label,
        end.x + 5.0f,
        end.y - 18.0f,
        12.0f * ui_scale(),
        color
    );
}

// Рисует скорость и отклонение от круговой
void Application::draw_debug_velocity_vectors() {
    std::optional<sim::Vec2> position;
    std::optional<sim::Vec2> velocity;

    if (camera.mode == CameraMode::FollowShip &&
        simulation_state.active_spacecraft().physically_present_in(camera.viewed_system_id)) {
        position = simulation_state.active_spacecraft().body.position;
        velocity = simulation_state.active_spacecraft().body.velocity;
    } else if (camera.mode == CameraMode::FollowMissile
        && camera.followed_missile) {
        const sim::Missile* missile = simulation_state.find_missile(
            *camera.followed_missile
        );

        if (missile && missile->current_system_id == camera.viewed_system_id) {
            position = missile->body.position;
            velocity = missile->body.velocity;
        }
    } else if (camera.mode == CameraMode::FollowStation
        && camera.followed_station) {
        const sim::OrbitalStation* station = simulation_state.find_station(
            *camera.followed_station
        );

        if (station && station->current_system_id == camera.viewed_system_id) {
            position = station->structural_origin();
            velocity = station->body.velocity;
        }
    }

    if (!position || !velocity) {
        return;
    }

    draw_debug_arrow(
        *position,
        *velocity,
        120.0f,
        sf::Color(80, 255, 125),
        "v abs " + engineering(velocity->length(), "m/s")
    );

    const sim::Vec2 relative_velocity = *velocity
        - simulation_state.circular_orbit_velocity_at(
            camera.viewed_system_id,
            *position
        );

    draw_debug_arrow(
        *position,
        relative_velocity,
        90.0f,
        sf::Color(255, 220, 70),
        "Δv круг " + engineering(relative_velocity.length(), "m/s")
    );
}

// Рисует диагностический слой F1
void Application::draw_debug_world_overlay() {
    if (active_system_is_solar()) {
        for (auto id : {scenarios::lr5_saturn, scenarios::lr5_pan}) {
            if (const auto source = simulation_state.gravity_source(camera.viewed_system_id, id))
                draw_debug_circle(source->position, source->radius, sf::Color(255, 75, 75, 210));
        }
    }

    draw_debug_station_geometry();
    draw_debug_entity_colliders();
    draw_debug_velocity_vectors();
}

// Строит неровный контур астероида
std::vector<sf::Vector2f> Application::asteroid_points(const sim::Asteroid& asteroid) const {
    std::vector<sf::Vector2f> result;
    std::uint32_t state = asteroid.geometry_seed;
    for (int i = 0; i < 11; ++i) {
        state = state * 1664525u + 1013904223u;
        const double radius = asteroid.radius * (0.76 + 0.24 * ((state >> 8) & 0xffff) / 65535.0);
        const double angle = 2.0 * sim::constants::pi * i / 11.0;
        result.push_back(world_to_screen(asteroid.body.position + sim::rotated(
            {std::cos(angle) * radius, std::sin(angle) * radius}, asteroid.body.angle)));
    }
    return result;
}

// Рисует астероиды и выбранную цель
void Application::draw_asteroids() {
    for (const auto& asteroid : simulation_state.asteroids()) {
        if (asteroid.current_system_id != camera.viewed_system_id) {
            continue;
        }

        const sf::Vector2f center = world_to_screen(asteroid.body.position);
        const float radius = static_cast<float>(asteroid.radius * zoom);
        const sf::Vector2u size = window.getSize();
        if (center.x < -radius || center.y < -radius
            || center.x > size.x + radius || center.y > size.y + radius) continue;
        sf::Color color = asteroid.motion == sim::AsteroidMotion::Static
            ? sf::Color(126, 128, 136) : asteroid.motion == sim::AsteroidMotion::Inertial
            ? sf::Color(158, 119, 84) : sf::Color(95, 145, 170);
        if (asteroid.shield_affected) color = sf::Color(90, 220, 255);
        if (radius < 3.0f) {
            sf::CircleShape dot(3.0f);
            dot.setOrigin(3.0f, 3.0f);
            dot.setPosition(center);
            dot.setFillColor(color);
            window.draw(dot);
        } else {
            const auto points = asteroid_points(asteroid);
            sf::ConvexShape shape(points.size());
            for (std::size_t i = 0; i < points.size(); ++i) shape.setPoint(i, points[i]);
            shape.setFillColor(color);
            shape.setOutlineThickness(1.0f);
            shape.setOutlineColor(sf::Color(205, 210, 220));
            window.draw(shape);
        }
        if (simulation_state.selected_target() == asteroid.id) {
            sf::CircleShape lock(std::max(9.0f, radius + 6.0f), 24);
            lock.setOrigin(lock.getRadius(), lock.getRadius());
            lock.setPosition(center);
            lock.setFillColor(sf::Color::Transparent);
            lock.setOutlineThickness(1.4f);
            lock.setOutlineColor(simulation_state.selected_target_in_range()
                ? sf::Color(70, 230, 255) : sf::Color(255, 150, 60));
            window.draw(lock);
        }
    }
}

// Рисует ракеты и их выхлоп
void Application::draw_missiles() {
    for (const auto& missile : simulation_state.missiles()) {
        if (missile.current_system_id != camera.viewed_system_id) {
            continue;
        }

        const bool homing = missile.type == sim::MissileType::Homing;

        const sf::Texture& texture = missile.heavy_sprite
            ? (homing ? heavy_homing_missile_texture : heavy_standard_missile_texture)
            : (homing ? homing_missile_texture : standard_missile_texture);
        const bool loaded = missile.heavy_sprite
            ? (homing ? heavy_homing_missile_loaded : heavy_standard_missile_loaded)
            : (homing ? homing_missile_loaded : standard_missile_loaded);
        const double length = missile.heavy_sprite
            ? (homing ? 34.0 : 28.0)
            : (homing ? 10.0 : 8.0);
        const double width = missile.heavy_sprite
            ? (homing ? 9.0 : 7.0)
            : (homing ? 3.0 : 2.5);

        if (missile.actual_thrust > 0.0) {
            const sim::Vec2 nozzle = missile.body.position
                - sim::rotated({length * 0.5, 0.0}, missile.body.angle);
            const double exhaust_length = missile.heavy_sprite ? 38.0 : 10.0;
            const sim::Vec2 tail = nozzle
                - sim::rotated({exhaust_length, 0.0}, missile.body.angle)
                * (0.8 + 0.2 * std::sin(visual_time * 30.0 + missile.id));

            sf::Vertex flame[]{
                sf::Vertex(world_to_screen(nozzle), sf::Color::White),
                sf::Vertex(world_to_screen(tail), sf::Color(40, 160, 255, 40))
            };
            window.draw(flame, 2, sf::Lines, sf::BlendAdd);
        }

        draw_texture_sprite(texture, loaded, missile.body.position, missile.body.angle,
                          length, width, homing ? sf::Color(75, 195, 220)
                                               : sf::Color(225, 170, 55),
                          true);
    }
}

// Рисует трассеры рельсотрона
void Application::draw_projectiles() {
    for (const auto& projectile : simulation_state.projectiles()) {
        if (projectile.current_system_id != camera.viewed_system_id) {
            continue;
        }

        const sim::Vec2 tail = projectile.body.position
            - projectile.body.velocity.normalized() * 18.0;
        const sf::Vertex tracer[]{
            sf::Vertex(world_to_screen(tail), sf::Color(70, 190, 255, 40)),
            sf::Vertex(world_to_screen(projectile.body.position), sf::Color(235, 250, 255))
        };
        window.draw(tracer, 2, sf::Lines, sf::BlendAdd);
    }
}

// Рисует частицы ударов и разрушений
void Application::draw_effect_particles() {
    for (const auto& particle : particles) {
        if (particle.current_system_id
            != camera.viewed_system_id) {
            continue;
        }

        const double remaining = sim::clamp(1.0 - particle.age / particle.lifetime, 0.0, 1.0);
        const float radius = std::max(0.8f,
            static_cast<float>(particle.size * zoom * (0.4 + 0.6 * remaining)));
        sf::CircleShape shape(radius, 14);
        shape.setOrigin(radius, radius);
        shape.setPosition(world_to_screen(particle.position));
        sf::Color color = particle.color;
        color.a = static_cast<sf::Uint8>(color.a * remaining);
        shape.setFillColor(color);
        window.draw(shape, sf::BlendAdd);
    }
}

// Рисует сопла и пламя двигателей
void Application::draw_engine_effects(const sim::Spacecraft& ship) {
    // Размер эффекта зависит от класса корабля
    const bool medium = ship.spacecraft_class == sim::SpacecraftClass::MediumCruiser;
    const bool battleship = ship.spacecraft_class == sim::SpacecraftClass::HeavyBattleship;
    const bool detailed_sprite = battleship
        ? battleship_loaded
        : medium ? cruiser_loaded : interceptor_loaded;

    // Каждое пламя начинается в физической точке двигателя
    for (const auto& engine : ship.engines) {
        const sim::Vec2 nozzle_world = ship.body.position
            + sim::rotated(engine.local_position, ship.body.angle);
        const bool main_engine = engine.role == sim::EngineRole::Main;
        const double aperture_radius = battleship
            ? (main_engine ? 20.0 : 12.0)
            : medium ? (main_engine ? 5.8 : 3.8)
            : (main_engine ? 1.7 : 1.05);
        if (diagnostics_visible || !detailed_sprite) {
            const float nozzle_radius = std::max(1.2f,
                static_cast<float>(aperture_radius * zoom));
            sf::CircleShape nozzle(nozzle_radius, 24);
            nozzle.setOrigin(nozzle_radius, nozzle_radius);
            nozzle.setPosition(world_to_screen(nozzle_world));
            nozzle.setFillColor(sf::Color(25, 31, 38, 185));
            nozzle.setOutlineThickness(1.0f);
            nozzle.setOutlineColor(diagnostics_visible ? sf::Color(80, 225, 255, 190)
                                                : sf::Color(115, 135, 145));
            window.draw(nozzle);
        }
        if (engine.actual_thrust <= 0.0) continue;

        // Реверсивный факел короче и направлен вперед
        const double full_reverse_thrust = engine.maximum_thrust * engine.reverse_thrust_factor;
        const double throttle = engine.reversing
            ? engine.actual_thrust / std::max(full_reverse_thrust, 1.0)
            : engine.actual_thrust / engine.maximum_thrust;
        const double pulse = 0.90 + 0.10 * std::sin(
            visual_time * 34.0 + engine.local_position.y * 0.37);
        const double flame_length = (engine.reversing
            ? (battleship ? (main_engine ? 70.0 : 45.0)
                : medium ? 30.0 : 9.0)
            : (battleship ? (main_engine ? 210.0 : 125.0)
                : medium ? (main_engine ? 82.0 : 58.0)
                : (main_engine ? 25.0 : 18.0)))
            * throttle * pulse;
        const double flame_width = aperture_radius
            * (engine.reversing ? 0.75 : 1.65) * (0.75 + 0.25 * throttle);
        const double exhaust_angle = engine.reversing
            ? ship.body.angle
            : ship.body.angle + engine.gimbal_angle + sim::constants::pi;
        const sim::Vec2 exhaust_direction = sim::rotated({1.0, 0.0}, exhaust_angle);
        const sim::Vec2 side = sim::perpendicular(exhaust_direction);

        // Несколько конусов создают объемное ядро пламени
        auto draw_cone = [&](double length_scale, double width_scale, sf::Color color) {
            sf::ConvexShape cone(3);
            cone.setPoint(0, world_to_screen(nozzle_world + side * (flame_width * width_scale)));
            cone.setPoint(1, world_to_screen(nozzle_world
                + exhaust_direction * (flame_length * length_scale)));
            cone.setPoint(2, world_to_screen(nozzle_world - side * (flame_width * width_scale)));
            cone.setFillColor(color);
            window.draw(cone, sf::BlendAdd);
        };
        draw_cone(1.15, 1.35, engine.reversing
            ? sf::Color(255, 125, 55, 75) : sf::Color(35, 120, 255, 105));
        draw_cone(0.88, 0.82, engine.reversing
            ? sf::Color(255, 190, 95, 155) : sf::Color(80, 200, 255, 175));
        draw_cone(0.58, 0.34, sf::Color(225, 250, 255, 235));

        const float glow_radius = std::max(1.0f,
            static_cast<float>(flame_width * zoom * 0.8));
        sf::CircleShape glow(glow_radius, 20);
        glow.setOrigin(glow_radius, glow_radius);
        glow.setPosition(world_to_screen(nozzle_world));
        glow.setFillColor(engine.reversing ? sf::Color(255, 155, 80, 150)
                                           : sf::Color(135, 225, 255, 180));
        window.draw(glow, sf::BlendAdd);

        // Частицы продолжают факел за основным конусом
        for (int i = 0; i < 4; ++i) {
            const double phase = std::fmod(visual_time * (2.2 + i * 0.17)
                + engine.local_position.y * 0.013 + i * 0.23, 1.0);
            const sim::Vec2 particle_position = nozzle_world
                + exhaust_direction * (flame_length * (0.45 + phase * 0.8))
                + side * (std::sin(phase * 19.0 + i) * flame_width * 0.65);
            const float radius = std::max(0.65f,
                static_cast<float>((1.0 - phase) * flame_width * zoom * 0.32));
            sf::CircleShape particle(radius, 12);
            particle.setOrigin(radius, radius);
            particle.setPosition(world_to_screen(particle_position));
            particle.setFillColor(engine.reversing ? sf::Color(255, 150, 70, 100)
                                                   : sf::Color(85, 190, 255, 110));
            window.draw(particle, sf::BlendAdd);
        }
    }
}

// Рисует корабли и башни
void Application::draw_spacecrafts() {
    for (const auto& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(camera.viewed_system_id)) {
            continue;
        }

        const bool medium = ship.spacecraft_class == sim::SpacecraftClass::MediumCruiser;
        const bool battleship = ship.spacecraft_class
            == sim::SpacecraftClass::HeavyBattleship;
        const sf::Texture& texture = battleship
            ? battleship_texture
            : medium ? cruiser_texture : interceptor_texture;
        const bool texture_loaded = battleship
            ? battleship_loaded
            : medium ? cruiser_loaded : interceptor_loaded;

        draw_texture_sprite(texture, texture_loaded,
                          ship.body.position, ship.body.angle, ship.length, ship.width,
                          battleship ? sf::Color(48, 57, 68)
                          : medium ? sf::Color(62, 70, 80)
                          : sf::Color(105, 125, 138),
                          medium || battleship, ship.alive() ? sf::Color::White
                                                : sf::Color(72, 66, 62, 175));

        // Реверсивный факел рисуется поверх корпуса
        draw_engine_effects(ship);

        if (ship.length * zoom < 5.0) {
            const sf::Vector2f center = world_to_screen(ship.body.position);
            sf::CircleShape marker(4.0f, 24);
            marker.setOrigin(4.0f, 4.0f);
            marker.setPosition(center);
            marker.setFillColor(ship.id == simulation_state.active_spacecraft_id_value()
                ? sf::Color(85, 230, 255)
                : sf::Color(170, 205, 220));
            window.draw(marker);
        }
        for (const auto& turret : ship.turrets) {
            const sim::Vec2 base = ship.body.position
                + sim::rotated(turret.local_position, ship.body.angle);
            const double angle = ship.body.angle + turret.local_angle;
            const sim::Vec2 muzzle = base + sim::rotated({24.0, 0.0}, angle);
            sf::Vertex barrel[]{sf::Vertex(world_to_screen(base), sf::Color(85, 95, 108)),
                               sf::Vertex(world_to_screen(muzzle), sf::Color(190, 210, 220))};
            window.draw(barrel, 2, sf::Lines);
            if (turret.muzzle_flash_timer > 0.0) {
                sf::CircleShape flash(5.0f);
                flash.setOrigin(5.0f, 5.0f);
                flash.setPosition(world_to_screen(muzzle));
                flash.setFillColor(sf::Color(180, 235, 255, 210));
                window.draw(flash, sf::BlendAdd);
            }
        }
        if (!ship.alive()) {
            for (int i = 0; i < 7; ++i) {
                const double angle = ship.body.angle + (0.35 + i * 0.73);
                const sim::Vec2 start = ship.body.position
                    + sim::rotated({ship.length * (0.02 + 0.025 * (i % 3)), 0.0}, angle);
                const sim::Vec2 end = start + sim::rotated(
                    {ship.length * (0.08 + 0.015 * (i % 2)), 0.0}, angle + 0.4);
                const sf::Vertex crack[]{
                    sf::Vertex(world_to_screen(start), sf::Color(18, 12, 10, 230)),
                    sf::Vertex(world_to_screen(end), sf::Color(5, 4, 4, 210))
                };
                window.draw(crack, 2, sf::Lines);
            }
        }
        if (ship.id == simulation_state.active_spacecraft_id_value() && ship.alive()) {
            const double half_length = ship.length * 0.5 + 4.0;
            const double half_width = ship.width * 0.5 + 4.0;
            const double arm = std::min(ship.length, ship.width) * 0.16 + 2.0;
            const sf::Color color(85, 230, 255, 175);
            const std::array<sim::Vec2, 4> corners{{
                {half_length, half_width}, {half_length, -half_width},
                {-half_length, half_width}, {-half_length, -half_width}
            }};
            for (const auto& corner : corners) {
                const double sign_x = corner.x > 0.0 ? -1.0 : 1.0;
                const double sign_y = corner.y > 0.0 ? -1.0 : 1.0;
                const sim::Vec2 world_corner = ship.body.position
                    + sim::rotated(corner, ship.body.angle);
                const sim::Vec2 horizontal = ship.body.position
                    + sim::rotated(corner + sim::Vec2{sign_x * arm, 0.0}, ship.body.angle);
                const sim::Vec2 vertical = ship.body.position
                    + sim::rotated(corner + sim::Vec2{0.0, sign_y * arm}, ship.body.angle);
                const sf::Vertex h[]{sf::Vertex(world_to_screen(world_corner), color),
                                     sf::Vertex(world_to_screen(horizontal), color)};
                const sf::Vertex v[]{sf::Vertex(world_to_screen(world_corner), color),
                                     sf::Vertex(world_to_screen(vertical), color)};
                window.draw(h, 2, sf::Lines);
                window.draw(v, 2, sf::Lines);
            }
        }
    }
}

// Рисует дальность захвата HOMING
void Application::draw_lock_range() {
    if (simulation_state.selected_weapon() != sim::WeaponType::HomingMissile) return;

    const float radius = static_cast<float>(simulation_state.active_spacecraft().target_acquisition_range * zoom);

    if (radius < 6.0f || radius > 10'000.0f) return;

    sf::CircleShape circle(radius, 160);
    circle.setOrigin(radius, radius);
    circle.setPosition(world_to_screen(simulation_state.active_spacecraft().body.position));
    circle.setFillColor(sf::Color::Transparent);
    circle.setOutlineThickness(1.0f);
    circle.setOutlineColor(sf::Color(70, 205, 235, 85));
    window.draw(circle);
}
