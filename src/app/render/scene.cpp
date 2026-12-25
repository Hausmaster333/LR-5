#include "sim/agents/agent_simulation.hpp"
#include "app/application.hpp"
#include "scenarios/frontier_models.hpp"
#include "app/view_model.hpp"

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
    draw_frame();
    window.display();
}

void Application::draw_frame() {
    // Сначала рисуем мир от дальних объектов к ближним
    window.clear(sf::Color(4, 7, 16));
    const bool show_strategic_map = strategic_map_visible();
    const auto* watched = observer_mode == ObserverMode::Sandbox && observed_object
        ? simulation_state.find_spacecraft(*observed_object) :
        observer_mode == ObserverMode::Off && camera.mode == CameraMode::FollowShip
            ? &simulation_state.active_spacecraft() : nullptr;
    const bool remote = watched && (observer_mode != ObserverMode::Sandbox || !detached) && !show_strategic_map &&
        watched->warp_drive.execution.state == sim::WarpState::Transit;
    if (remote) draw_transit(*watched);
    else draw_stars();

    if (show_strategic_map) {
        draw_strategic_map();
        draw_route_focus();
    } else if (!remote) {
        draw_celestial_bodies();
        // На дальнем плане миниатюры навигации должны оставаться над точками флота.
        const bool overlay = camera.zoom < .012 * ui_scale();
        if (!overlay && tactical_beacons_visible()) draw_navigation_beacons();
        draw_stations();

        draw_asteroids();
        draw_missiles();
        draw_projectiles();
        draw_effect_particles();
        draw_warp_effects();
        draw_spacecrafts();
        if (overlay && tactical_beacons_visible()) draw_navigation_beacons();
        draw_lock_range();
    }

    if (diagnostics_visible && !show_strategic_map && !remote) {
        draw_debug_world_overlay();
    }
    if (previous_transit != remote && chart_ready) chart_fade_until = visual_time + .35;
    previous_transit = remote;
    blend_charts(watched && !show_strategic_map && watched->warp_drive.active());
    if (panels_hidden) return;
    // Лабораторные подробности вызываются отдельно от игрового слоя.
    if (observer_mode != ObserverMode::Off) {
        draw_observer_ui();
    } else if (show_strategic_map) {
        draw_navigation_ui();
    } else {
        draw_pilot_ui();
        if (font_loaded && diagnostics_visible) {
            draw_radar();
            draw_diagnostics();
            draw_missile_panel();
        }
        if (font_loaded && help_visible) draw_help();
    }
    if (observer_mode == ObserverMode::Off && !navigation.search_open) draw_route_preview_panel();
    if (font_loaded) draw_session_bar();
}

// Рисует звездный фон
void Application::draw_stars() {
    const sf::Vector2u size = window.getSize();
    if (sky_ready) {
        window.clear(sf::Color::Black);
        draw_sky_layer(SkyLayer::Background, screen_center(), std::max(size.x, size.y) * .55f, 3.7f, 1.f);
    }
    star_points.clear();
    const float depth = static_cast<float>(std::log(camera.zoom));
    for (const auto& star : stars) {
        const float factor = 1.f + .004f * depth * star.brightness;
        const sf::Vector2f point{(.5f + (star.x - .5f) * factor) * size.x,
                                 (.5f + (star.y - .5f) * factor) * size.y};
        const auto light = static_cast<sf::Uint8>(95 + star.brightness * 155);
        star_points.append({point, {light, light, 255}});
        if (star.brightness > .97f) draw_light(point, 3 * ui_scale(), {115, 177, 255, 110});
    }
    window.draw(star_points);
}

// Переводит цвет симуляции в цвет SFML
sf::Color Application::body_color(const sim::RgbColor& color, sf::Uint8 alpha) const {
    return sf::Color(color.red, color.green, color.blue, alpha);
}

// Рисует направленный эффект текущего варп-прыжка
void Application::draw_warp_effects() {
    for (const sim::SpacecraftRead& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(camera.viewed_system_id)) {
            continue;
        }

        if (!ship.warp_drive.active()) {
            continue;
        }

        const auto& warp = ship.warp_drive;
        const double progress = app::warp_presentation(warp, simulation_state.tick()).progress;
        const sf::Vector2f center = world_to_screen(ship.body.position);
        const sim::Vec2 forward = sim::rotated({1.0, 0.0}, ship.body.angle);
        const sim::Vec2 side = sim::perpendicular(forward);
        const sim::Vec2 nose = ship.world_point({ship.length * 0.58, 0});
        const sim::Vec2 stern = ship.world_point({-ship.length * 0.48, 0});
        const double pulse = 0.5 + 0.5 * std::sin(visual_time * 18.0);
        const double length_factor = warp.execution.state == sim::WarpState::Preparing ? 0.45 + 0.35 * progress
            : warp.execution.state == sim::WarpState::Opening ? 0.8 + 1.2 * progress
            : warp.execution.state == sim::WarpState::Transit ? 2.4
            : warp.execution.state == sim::WarpState::Exiting ? 1.7 * (1.0 - progress)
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

        if (warp.execution.state == sim::WarpState::Preparing) {
            for (int index = -2; index <= 2; index++) {
                const double offset = static_cast<double>(index) * ship.width * 0.16;
                const sim::Vec2 start = stern + side * offset;
                const sim::Vec2 end = ship.structural_origin() + side * offset
                    + forward * (ship.length * (0.15 + 0.25 * progress));

                draw_energy_line(start, end, sf::Color(70, 225, 255, 95));
            }
        }

        if (warp.execution.state == sim::WarpState::Opening
            || warp.execution.state == sim::WarpState::Transit) {
            sf::ConvexShape lens(4);

            lens.setPoint(0, world_to_screen(nose + forward * effect_length));
            lens.setPoint(1, world_to_screen(nose + side * effect_width));
            lens.setPoint(2, world_to_screen(nose - forward * (ship.length * 0.12)));
            lens.setPoint(3, world_to_screen(nose - side * effect_width));
            lens.setFillColor(sf::Color(50, 210, 255, warp.execution.state == sim::WarpState::Transit ? 75 : 45));
            lens.setOutlineThickness(1.0f);
            lens.setOutlineColor(sf::Color(130, 245, 255, 150));
            window.draw(lens, sf::BlendAdd);
        }

        if (warp.execution.state == sim::WarpState::Transit
            || warp.execution.state == sim::WarpState::Exiting
            || warp.execution.state == sim::WarpState::Cooldown) {
            for (int index = -3; index <= 3; index++) {
                const double offset = static_cast<double>(index) * ship.width * 0.12;
                const sim::Vec2 start = stern + side * offset - forward * (effect_length * 0.65);
                const sim::Vec2 end = nose + side * offset + forward * (effect_length * 0.45);

                draw_energy_line(start, end, sf::Color(95, 235, 255, 145));
            }
        }

        if (warp.execution.current_route_index + 1 < warp.execution.route.beacon_ids.size()) {
            const sim::BeaconRead* target = simulation_state.find_beacon(
                warp.execution.route.beacon_ids[warp.execution.current_route_index + 1]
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
    if (loaded && length * camera.zoom >= 5.0) {
        sf::Sprite sprite(texture);
        const sf::Vector2u size = texture.getSize();
        sprite.setOrigin(size.x * 0.5f, size.y * 0.5f);
        sprite.setPosition(center);
        const float scale_x = static_cast<float>(length * camera.zoom / size.x);
        const float scale_y = static_cast<float>(width * camera.zoom / size.y);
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
    for (const sim::OrbitalStationRead& station : simulation_state.stations()) {
        if (station.current_system_id != camera.viewed_system_id) {
            continue;
        }

    const sim::Vec2 structural_origin = station.structural_origin();
    const sf::Vector2f center = world_to_screen(structural_origin);
    // Щит виден только при разумном экранном размере
    const float shield = static_cast<float>(station.shield_radius * camera.zoom);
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
    const bool watching = observer_mode == ObserverMode::Sandbox && observed_object == station.id;
    if (watching && !panels_hidden) {
        const auto radius = static_cast<float>(game.terminal_range(station.id) * camera.zoom);
        if (radius > 4 && radius < 20000) {
            sf::CircleShape zone(radius, 144);
            zone.setOrigin(radius, radius);
            zone.setPosition(center);
            zone.setFillColor(sf::Color::Transparent);
            zone.setOutlineThickness(1.5f);
            zone.setOutlineColor({119, 196, 177, 175});
            window.draw(zone);
        }
    }
    // Корпус станции рисуется поверх поля
    const auto model = simulation_state.model_of(station.id);
    const auto* art = model ? simulation_state.models().try_get<scenarios::HullArtwork>(*model) : nullptr;
    const auto skin = art ? object_textures.find(art->sprite) : object_textures.end();
    const bool custom = skin != object_textures.end();
    draw_texture_sprite(custom ? skin->second : station_texture, custom || (station_loaded && art),
                        structural_origin, station.body.angle, station.width, station.height,
                        sf::Color(75, 86, 99), true);

    if (!panels_hidden && !watching && font_loaded && center.x >= 0 && center.x <= window.getSize().x &&
        center.y >= 0 && center.y <= window.getSize().y) {
        const auto& ports = game.outposts();
        const auto site = std::ranges::find(ports, station.id, &sim::Outpost::station);
        const auto* beacon = site == ports.end() ? nullptr : simulation_state.map_beacon(site->beacon);
        const bool separate = beacon ?
            (structural_origin - beacon->body.position).length() * camera.zoom > 32 * ui_scale() : shield > 4.f;
        if (separate) {
            const auto tint = sf::Color(239, 226, 190);
            if (shield < 5.f * ui_scale()) {
                sf::CircleShape marker(4.f * ui_scale(), 6);
                marker.setOrigin(marker.getRadius(), marker.getRadius());
                marker.setPosition(center);
                marker.setFillColor(tint);
                window.draw(marker);
            }
            const auto label = station.name + " №" + std::to_string(station.id);
            draw_text(label, center.x + std::clamp(shield + 6.f, 12.f * ui_scale(), 90.f * ui_scale()),
                      center.y - 9 * ui_scale(), 13 * ui_scale(), tint);
        }
    }

    if (panels_hidden || station.width * camera.zoom < 14) continue;
    // Порты показывают занятость и готовность к стыковке
    const auto solution = watching ? sim::DockingSolution{} : simulation_state.docking_solution();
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
        sf::CircleShape marker(std::max(2.0f, static_cast<float>(8.0 * camera.zoom)), 20);
        marker.setOrigin(marker.getRadius(), marker.getRadius());
        marker.setPosition(point);
        marker.setFillColor(sf::Color::Transparent);
        marker.setOutlineThickness(1.2f);
        marker.setOutlineColor(color);
        if (station.width * camera.zoom > 30) draw_light(point, 10 * ui_scale(), color);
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
    const float radius = static_cast<float>(world_radius * camera.zoom);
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
    for (const sim::OrbitalStationRead& station : simulation_state.stations()) {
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
    for (const sim::OrbitalStationRead& station : simulation_state.stations()) {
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

    for (const sim::SpacecraftRead& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(system_id)) {
            continue;
        }

        for (const sim::CircleCollider& collider : ship.colliders) {
            draw_debug_circle(
                ship.world_point(collider.local_center),
                collider.radius,
                sf::Color(65, 220, 255, 220)
            );
        }

        draw_debug_cross(ship.body.position, sf::Color(80, 235, 255), 5.0f);
    }

    for (const sim::AsteroidRead& asteroid : simulation_state.asteroids()) {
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

    for (const sim::MissileRead& missile : simulation_state.missiles()) {
        if (missile.current_system_id != system_id) {
            continue;
        }

        draw_debug_circle(
            missile.body.position,
            missile.collision_radius,
            sf::Color(255, 70, 210, 230)
        );
    }

    for (const sim::ProjectileRead& projectile : simulation_state.projectiles()) {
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
        const sim::MissileRead* missile = simulation_state.find_missile(
            *camera.followed_missile
        );

        if (missile && missile->current_system_id == camera.viewed_system_id) {
            position = missile->body.position;
            velocity = missile->body.velocity;
        }
    } else if (camera.mode == CameraMode::FollowStation
        && camera.followed_station) {
        const sim::OrbitalStationRead* station = simulation_state.find_station(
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
    if (const auto* system = simulation_state.map_system(camera.viewed_system_id)) {
        for (const auto& body : system->celestial_bodies) {
            if (const auto source = simulation_state.gravity_source(system->id, body.id))
                draw_debug_circle(source->position, source->radius, sf::Color(255, 75, 75, 210));
        }
    }

    draw_debug_station_geometry();
    draw_debug_entity_colliders();
    draw_debug_velocity_vectors();
}

// Строит неровный контур астероида
std::vector<sf::Vector2f> Application::asteroid_points(const sim::AsteroidRead& asteroid) const {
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
        const float radius = static_cast<float>(asteroid.radius * camera.zoom);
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
            // Фактура вращается вместе с контуром. Физический астероид не является залежью.
            const auto rock = object_textures.find("ore");
            if (radius > 5 && rock != object_textures.end()) {
                const auto dimensions = sf::Vector2f(rock->second.getSize());
                const auto tint = sf::Color(245, 242, 240, sf::Uint8(210 * std::min(1.f, (radius - 5) / 10)));
                sf::VertexArray mesh(sf::TriangleFan);
                mesh.append({center, tint, dimensions * .5f});
                for (std::size_t i = 0; i <= points.size(); ++i) {
                    const double a = 2 * sim::constants::pi * i / points.size();
                    mesh.append({points[i % points.size()], tint, dimensions * .5f +
                        sf::Vector2f(.22f * dimensions.x * std::cos(a), -.22f * dimensions.y * std::sin(a))});
                }
                window.draw(mesh, &rock->second);
            }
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

        const sf::Texture& texture = homing ? homing_missile_texture : standard_missile_texture;
        const bool loaded = homing ? homing_missile_loaded : standard_missile_loaded;
        const double width = missile.collision_radius * 1.5;
        const double length = width * 3.0;

        if (missile.actual_thrust > 0.0) {
            const sim::Vec2 nozzle = missile.body.position
                - sim::rotated({length * 0.5, 0.0}, missile.body.angle);
            const double exhaust_length = length;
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
            static_cast<float>(particle.size * camera.zoom * (0.4 + 0.6 * remaining)));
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
void Application::draw_engine_effects(const sim::SpacecraftRead& ship, bool detailed_sprite) {

    if (!ship.alive() || ship.docked() || !ship.physically_present()) return;
    const auto plume = [&](sim::Vec2 nozzle_world, sim::Vec2 exhaust_direction,
                           double aperture_radius, double intensity, bool reverse, double phase_offset) {
        const double pulse = 0.90 + 0.10 * std::sin(
            visual_time * 34.0 + phase_offset * 0.37);
        const double flame_length = std::max(3.0 / camera.zoom,
            aperture_radius * (reverse ? 5.0 : 13.0) * intensity * pulse);
        const double flame_width = std::max(0.9 / camera.zoom,
            aperture_radius * (reverse ? 0.75 : 1.65) * (0.75 + 0.25 * intensity));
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
        draw_cone(1.15, 1.35, reverse
            ? sf::Color(255, 125, 55, 75) : sf::Color(35, 120, 255, 105));
        draw_cone(0.88, 0.82, reverse
            ? sf::Color(255, 190, 95, 155) : sf::Color(80, 200, 255, 175));
        draw_cone(0.58, 0.34, sf::Color(225, 250, 255, 235));

        const float glow_radius = std::max(1.0f,
            static_cast<float>(flame_width * camera.zoom * 0.8));
        sf::CircleShape glow(glow_radius, 20);
        glow.setOrigin(glow_radius, glow_radius);
        glow.setPosition(world_to_screen(nozzle_world));
        glow.setFillColor(reverse ? sf::Color(255, 155, 80, 150)
                                  : sf::Color(135, 225, 255, 180));
        window.draw(glow, sf::BlendAdd);

        // Частицы продолжают факел за основным конусом
        for (int i = 0; i < 4; ++i) {
            const double phase = std::fmod(visual_time * (2.2 + i * 0.17)
                + phase_offset * 0.013 + i * 0.23, 1.0);
            const sim::Vec2 particle_position = nozzle_world
                + exhaust_direction * (flame_length * (0.45 + phase * 0.8))
                + side * (std::sin(phase * 19.0 + i) * flame_width * 0.65);
            const float radius = std::max(0.65f,
                static_cast<float>((1.0 - phase) * flame_width * camera.zoom * 0.32));
            sf::CircleShape particle(radius, 12);
            particle.setOrigin(radius, radius);
            particle.setPosition(world_to_screen(particle_position));
            particle.setFillColor(reverse ? sf::Color(255, 150, 70, 100)
                                      : sf::Color(85, 190, 255, 110));
            window.draw(particle, sf::BlendAdd);
        }
    };

    // Автоматика задаёт одну силу через центр масс. Показываем её с обратной
    // стороны корпуса, даже когда его продольная ось не совпадает с ускорением.
    const auto power = ship.assisted_throttle.length();
    if (power > 0) {
        const auto exhaust = -ship.assisted_throttle / power;
        const auto local = sim::rotated(exhaust, -ship.body.angle);
        const auto intensity = std::cbrt(power);
        if (!detailed_sprite) {
            const auto radius = 0.42 / std::hypot(local.x / ship.length, local.y / ship.width);
            plume(ship.structural_origin() + exhaust * radius, exhaust,
                  ship.width * 0.09, intensity, local.x > 0.7, ship.id);
        } else if (local.x < -0.7) {
            // Основное сопло на корме спрайта. Ось струи учитывает боковую составляющую.
            plume(ship.world_point({-0.40 * ship.length, 0}), exhaust, ship.width * 0.09,
                  intensity, false, ship.id);
        } else {
            // Бортовые струи торможения и манёвра не должны выходить из носа.
            const bool braking = local.x > 0.7;
            for (double side : {-1.0, 1.0}) {
                if (side * local.y < -0.15) continue;
                const auto port = ship.world_point({(braking ? 0.05 : -0.16) * ship.length,
                                                    side * (braking ? 0.26 : 0.35) * ship.width});
                plume(port, exhaust, ship.width * 0.075, intensity, braking, ship.id + side);
            }
        }
        return;
    }

    // Для ручного управления известна тяга каждого двигателя и его точка установки.
    for (const auto& engine : ship.engines) {
        const sim::Vec2 nozzle_world = ship.world_point(engine.local_position);
        const bool main_engine = engine.role == sim::EngineRole::Main;
        const double aperture_radius = ship.width * (main_engine ? 0.08 : 0.05);
        if (diagnostics_visible || !detailed_sprite) {
            const float nozzle_radius = std::max(1.2f,
                static_cast<float>(aperture_radius * camera.zoom));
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
        const double exhaust_angle = ship.body.angle + engine.mounting_angle + engine.gimbal_angle
            + (engine.reversing ? 0.0 : sim::constants::pi);
        plume(nozzle_world, sim::rotated({1.0, 0.0}, exhaust_angle), aperture_radius,
              throttle, engine.reversing, engine.local_position.y);
    }
}

bool Application::has_artwork(std::uint32_t id) const {
    const auto model = simulation_state.model_of(id);
    return model && simulation_state.models().try_get<scenarios::HullArtwork>(*model);
}

// Рисует корабли и башни
void Application::draw_spacecrafts() {
    for (const auto& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(camera.viewed_system_id)) {
            continue;
        }

        const bool artwork = hull_loaded && has_artwork(ship.id);
        draw_texture_sprite(hull_texture, artwork, ship.structural_origin(),
                            ship.body.angle, ship.length, ship.width, sf::Color(105, 125, 138),
                            false, ship.alive() ? sf::Color::White : sf::Color(72, 66, 62, 175));

        // Реверсивный факел рисуется поверх корпуса
        draw_engine_effects(ship, artwork);
        if (ship.alive() && artwork && ship.length * camera.zoom > 35) {
            for (const auto side : {-1, 1}) {
                const auto point = ship.world_point({-.35 * ship.length, .44 * ship.width * side});
                draw_light(world_to_screen(point), 4.5f * ui_scale(), side > 0
                    ? sf::Color(255, 93, 73) : sf::Color(62, 244, 211));
            }
        }

        if (ship.length * camera.zoom < 5.0) {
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
            const sim::Vec2 base = ship.world_point(turret.local_position);
            const double angle = ship.body.angle + turret.local_angle;
            const sim::Vec2 muzzle = base + sim::rotated({turret.muzzle_offset, 0.0}, angle);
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
        const bool watching = observer_mode == ObserverMode::Sandbox && observed_object == ship.id;
        if (!panels_hidden && ship.alive() && (watching ||
            (observer_mode == ObserverMode::Off && ship.id == simulation_state.active_spacecraft_id_value()))) {
            const double half_length = ship.length * 0.5 + 4.0;
            const double half_width = ship.width * 0.5 + 4.0;
            const double arm = std::min(ship.length, ship.width) * 0.16 + 2.0;
            const auto color = watching ? sf::Color(255, 183, 85) : sf::Color(85, 230, 255, 175);
            const std::array<sim::Vec2, 4> corners{{
                {half_length, half_width}, {half_length, -half_width},
                {-half_length, half_width}, {-half_length, -half_width}
            }};
            for (const auto& corner : corners) {
                const double sign_x = corner.x > 0.0 ? -1.0 : 1.0;
                const double sign_y = corner.y > 0.0 ? -1.0 : 1.0;
                const sim::Vec2 world_corner = ship.world_point(corner);
                const sim::Vec2 horizontal = ship.world_point(corner + sim::Vec2{sign_x * arm, 0.0});
                const sim::Vec2 vertical = ship.world_point(corner + sim::Vec2{0.0, sign_y * arm});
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

    const float radius = static_cast<float>(simulation_state.active_spacecraft().target_acquisition_range * camera.zoom);

    if (radius < 6.0f || radius > 10'000.0f) return;

    sf::CircleShape circle(radius, 160);
    circle.setOrigin(radius, radius);
    circle.setPosition(world_to_screen(simulation_state.active_spacecraft().body.position));
    circle.setFillColor(sf::Color::Transparent);
    circle.setOutlineThickness(1.0f);
    circle.setOutlineColor(sf::Color(70, 205, 235, 85));
    window.draw(circle);
}
