#include "app/CameraController.hpp"
#include "sim/Simulation.hpp"

#include <SFML/Graphics.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <string>

// Преобразует UTF-8 строку для SFML
sf::String utf8(const std::string& value) {
    return sf::String::fromUtf8(value.begin(), value.end());
}

// Форматирует число с заданной точностью
std::string fixed(double value, int precision = 1) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

// Добавляет инженерный префикс единицы
std::string engineering(double value, const char* unit) {
    const double absolute = std::abs(value);
    if (absolute >= 1e9) return fixed(value / 1e9, 2) + " G" + unit;
    if (absolute >= 1e6) return fixed(value / 1e6, 2) + " M" + unit;
    if (absolute >= 1e3) return fixed(value / 1e3, 2) + " k" + unit;
    return fixed(value, 2) + " " + unit;
}

// Возвращает имя оружия для HUD
const char* weapon_name(sim::WeaponType weapon) {
    if (weapon == sim::WeaponType::StandardMissile) return "STD MISSILE";
    if (weapon == sim::WeaponType::HomingMissile) return "HOMING";
    return "RAILGUN";
}

// Возвращает имя класса корабля
const char* class_name(sim::SpacecraftClass type) {
    if (type == sim::SpacecraftClass::Interceptor) {
        return "INTERCEPTOR";
    }

    if (type == sim::SpacecraftClass::MediumCruiser) {
        return "MEDIUM CRUISER";
    }

    return "HEAVY BATTLESHIP";
}

// Возвращает состояние коррекции орбиты
const char* stationkeeping_name(sim::StationkeepingState state) {
    if (state == sim::StationkeepingState::Off) {
        return "OFF";
    }

    if (state == sim::StationkeepingState::Correcting) {
        return "CORRECTING";
    }

    return "IDLE";
}

class Application {
public:
    // Создает окно, симуляцию и ресурсы
    Application()
        : window(sf::VideoMode(1280, 720), utf8("Орбитальный комплекс — симулятор"), sf::Style::Default), simulation_state(42) {
        window.setVerticalSyncEnabled(true);
        window.setKeyRepeatEnabled(false);
        load_assets();
        create_stars();
        follow_ship();
    }

    // Запускает главный цикл приложения
    int run() {
        sf::Clock clock;
        double accumulator = 0.0;
            // Физика получает одинаковые шаги 1/120 с
        while (window.isOpen()) {
            const double frame_time = std::min(0.25f, clock.restart().asSeconds());
            frames_per_second = frames_per_second <= 0.0 ? 1.0 / std::max(frame_time, 1e-6)
                : frames_per_second * 0.92 + (1.0 / std::max(frame_time, 1e-6)) * 0.08;
            process_events();
            if (!paused) {
                accumulator += frame_time * time_warp_values[time_warp_index];
                const sim::ControlState controls = read_controls();

                int physics_steps = 0;

                while (accumulator >= sim::constants::fixed_time_step
                    && physics_steps < maximum_steps_per_frame) {
                    simulation_state.step(sim::constants::fixed_time_step, controls);
                    accumulator -= sim::constants::fixed_time_step;
                    physics_steps++;
                }

                if (accumulator >= sim::constants::fixed_time_step
                    && time_warp_index > 0) {
                    time_warp_index--;
                    show_status("Warp автоматически снижен: процессор не успевает");
                }
            } else {
                accumulator = 0.0;
            }
            visual_time += frame_time;
            status_timer = std::max(0.0, status_timer - frame_time);
            update_camera(frame_time);
            simulation_state.maintain_asteroid_field(camera.position, visible_world_radius());
            update_effects(frame_time);
            const bool should_show_panel = !simulation_state.missiles().empty() && !missile_panel_hidden;
            missile_panel_open = sim::clamp(missile_panel_open
                + (should_show_panel ? 5.0 : -5.0) * frame_time, 0.0, 1.0);
            render();
        }
        return 0;
    }

private:
    struct Star { float x; float y; float brightness; };
    struct EffectParticle {
        sim::Vec2 position{};
        sim::Vec2 velocity{};
        double age{0.0};
        double lifetime{1.0};
        double size{2.0};
        sf::Color color{sf::Color::White};
    };

    // Загружает текстуру из каталогов запуска
    bool load_texture(sf::Texture& texture, const std::string& name) {
        const std::array<std::string, 3> paths{
            "assets/" + name, "../assets/" + name, "../../assets/" + name
        };
        for (const auto& path : paths) {
            if (texture.loadFromFile(path)) {
                texture.setSmooth(true);
                return true;
            }
        }
        return false;
    }

    // Загружает шрифт и спрайты
    void load_assets() {
        const std::array<const char*, 4> fonts{
            "assets/DejaVuSans.ttf", "C:/Windows/Fonts/segoeui.ttf",
            "C:/Windows/Fonts/arial.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
        };
        // Сначала ищем шрифт проекта, затем системный
        for (const char* path : fonts) {
            if (font.loadFromFile(path)) { font_loaded = true; break; }
        }
        interceptor_loaded = load_texture(interceptor_texture, "ship.png");
        cruiser_loaded = load_texture(cruiser_texture, "heavy_cruiser.png");
        battleship_loaded = load_texture(battleship_texture, "heavy_battleship.png");
        station_loaded = load_texture(station_texture, "station.png");
        standard_missile_loaded = load_texture(standard_missile_texture, "standard_missile.png");
        homing_missile_loaded = load_texture(homing_missile_texture, "homing_missile.png");
        heavy_standard_missile_loaded = load_texture(
            heavy_standard_missile_texture,
            "heavy_standard_missile.png"
        );
        heavy_homing_missile_loaded = load_texture(
            heavy_homing_missile_texture,
            "heavy_homing_missile.png"
        );
    }

    // Создает постоянный фон из звезд
    void create_stars() {
        std::mt19937 random(20260621);
        std::uniform_real_distribution<float> unit(0.0f, 1.0f);
        for (int i = 0; i < 260; ++i) stars.push_back({unit(random), unit(random), unit(random)});
    }

    // Создает частицы в точке события
    void spawn_burst(const sim::SimulationEvent& event, int count, sf::Color color,
                    double speed, double lifetime, double size) {
        for (int i = 0; i < count; ++i) {
            const double angle = effect_angle(effect_random);
            const double factor = 0.25 + 0.75 * effect_unit(effect_random);
            EffectParticle particle;
            particle.position = event.position;
            particle.velocity = event.velocity
                + sim::Vec2{std::cos(angle), std::sin(angle)} * (speed * factor);
            particle.lifetime = lifetime * (0.55 + 0.75 * effect_unit(effect_random));
            particle.size = size * (0.45 + 0.85 * effect_unit(effect_random));
            particle.color = color;
            particles.push_back(particle);
        }
    }

    // Обновляет события и частицы
    void update_effects(double dt) {
        // Частицы не влияют на физику
        for (const auto& event : simulation_state.consume_events()) {
            switch (event.type) {
                case sim::SimulationEventType::ShieldImpact:
                    spawn_burst(event, 18, sf::Color(75, 205, 255, 220),
                               45.0, 0.65, 2.8);
                    break;
                case sim::SimulationEventType::StationImpact:
                    spawn_burst(event, 38, sf::Color(255, 155, 65, 235),
                               90.0, 1.2, 4.0);
                    break;
                case sim::SimulationEventType::AsteroidDestroyed:
                    spawn_burst(event, 30, sf::Color(210, 155, 95, 235),
                               75.0, 1.0, 3.3);
                    break;
                case sim::SimulationEventType::SpacecraftDestroyed:
                    spawn_burst(event, 90, sf::Color(255, 105, 45, 245),
                               125.0, 1.8, 5.0);
                    spawn_burst(event, 38, sf::Color(175, 225, 255, 230),
                               80.0, 1.1, 3.0);
                    if (event.entity_id == simulation_state.active_spacecraft_id_value()) {
                        show_status("Корабль уничтожен. Tab — другой корабль, R — перезапуск");
                    }
                    break;
                case sim::SimulationEventType::CelestialImpact:
                    spawn_burst(event, 110, sf::Color(255, 125, 55, 245),
                                160.0, 2.0, 6.0);
                    break;
            }
        }
        for (auto& particle : particles) {
            particle.age += dt;
            particle.position += particle.velocity * dt;
            particle.velocity *= std::pow(0.45, dt);
        }
        particles.erase(std::remove_if(particles.begin(), particles.end(),
            [](const EffectParticle& particle) { return particle.age >= particle.lifetime; }),
            particles.end());
    }

    // Вычисляет масштаб интерфейса
    float ui_scale() const {
        const sf::Vector2u size = window.getSize();
        const float scale = std::min(size.x / 1280.0f, size.y / 720.0f);
        return std::max(1.0f, std::min(scale, 2.25f));
    }

    // Возвращает центр окна в пикселях
    sf::Vector2f screen_center() const {
        const sf::Vector2u size = window.getSize();
        return {size.x * 0.5f, size.y * 0.5f};
    }

    // Переводит мировую координату в экранную
    sf::Vector2f world_to_screen(const sim::Vec2& point) const {
        const sf::Vector2f center = screen_center();
        return {center.x + static_cast<float>((point.x - camera.position.x) * zoom),
                center.y - static_cast<float>((point.y - camera.position.y) * zoom)};
    }

    // Переводит координату курсора в мировую
    sim::Vec2 screen_to_world(sf::Vector2i point) const {
        const sf::Vector2f center = screen_center();
        return {camera.position.x + (point.x - center.x) / zoom,
                camera.position.y - (point.y - center.y) / zoom};
    }

    // Возвращает видимый радиус мира
    double visible_world_radius() const {
        const sf::Vector2u size = window.getSize();
        return 0.5 * std::sqrt(static_cast<double>(size.x) * size.x
            + static_cast<double>(size.y) * size.y) / zoom;
    }

    // Возвращает камеру к кораблю
    void follow_ship() {
        camera.follow_ship(simulation_state.active_spacecraft().body.position);
    }

    // Обновляет положение камеры
    void update_camera(double dt) {
        std::optional<sim::Vec2> missile_position;
        if (camera.mode == CameraMode::FollowMissile && camera.followed_missile) {
            if (const auto* missile = simulation_state.find_missile(*camera.followed_missile)) {
                missile_position = missile->body.position;
            }
        }

        if (camera.update_tracked_position(simulation_state.active_spacecraft().body.position,
                missile_position, simulation_state.station().structural_origin())) {
            show_status("Отслеживаемая ракета завершила полёт");
        }
        if (camera.mode != CameraMode::Free) return;
        sim::Vec2 direction;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Left)) direction.x -= 1.0;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Right)) direction.x += 1.0;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Up)) direction.y += 1.0;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Down)) direction.y -= 1.0;
        if (direction.length_squared() > 0.0) {
            camera.position += direction.normalized() * (700.0 / zoom) * dt;
        }
    }

    // Считывает управление двигателями
    sim::ControlState read_controls() const {
        sim::ControlState result;
        if (!simulation_state.active_spacecraft().alive()
            || simulation_state.active_spacecraft().docked()) return result;
        result.central_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::W);
        result.left_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::Q);
        result.right_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::E);
        result.retro_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::S);
        result.gimbal_left = sf::Keyboard::isKeyPressed(sf::Keyboard::A);
        result.gimbal_right = sf::Keyboard::isKeyPressed(sf::Keyboard::D);
        return result;
    }

    // Обрабатывает события SFML
    void process_events() {
        sf::Event event{};
            // Интерфейс обрабатывает клик раньше игрового мира
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window.close();
            if (event.type == sf::Event::Resized) {
                window.setView(sf::View(sf::FloatRect(0.0f, 0.0f,
                    static_cast<float>(event.size.width), static_cast<float>(event.size.height))));
            }
            if (event.type == sf::Event::KeyPressed) handle_key(event.key.code);
            if (event.type == sf::Event::MouseWheelScrolled) {
                zoom = sim::clamp(zoom * std::pow(1.7, event.mouseWheelScroll.delta),
                                   minimum_zoom, maximum_zoom);
            }
            if (event.type == sf::Event::MouseButtonPressed
                && event.mouseButton.button == sf::Mouse::Left) {
                const sf::Vector2i point(event.mouseButton.x, event.mouseButton.y);
                if (!handle_missile_panel_click(point) && !handle_radar_click(point)) {
                    const auto result = simulation_state.select_target(screen_to_world(point),
                        std::max(5.0, 18.0 / zoom));
                    if (result.status == sim::TargetSelectionStatus::OutOfRange) {
                        show_status("Цель вне дальности: " + fixed(result.distance / 1000.0, 2) + " км");
                    }
                }
            }
            if (event.type == sf::Event::MouseButtonPressed
                && event.mouseButton.button == sf::Mouse::Right) {
                dragging_camera = true;
                last_mouse_position = {event.mouseButton.x, event.mouseButton.y};
                camera.enter_free_mode();
            }
            if (event.type == sf::Event::MouseButtonReleased
                && event.mouseButton.button == sf::Mouse::Right) dragging_camera = false;
            if (event.type == sf::Event::MouseMoved && dragging_camera) {
                const sf::Vector2i current(event.mouseMove.x, event.mouseMove.y);
                const sf::Vector2i delta = current - last_mouse_position;
                camera.position.x -= delta.x / zoom;
                camera.position.y += delta.y / zoom;
                last_mouse_position = current;
            }
        }
    }

    // Обрабатывает одноразовое нажатие клавиши
    void handle_key(sf::Keyboard::Key key) {
        if (key == sf::Keyboard::Escape) window.close();
        if (key == sf::Keyboard::Num1) simulation_state.set_selected_weapon(sim::WeaponType::StandardMissile);
        if (key == sf::Keyboard::Num2) simulation_state.set_selected_weapon(sim::WeaponType::HomingMissile);
        if (key == sf::Keyboard::Num3) simulation_state.set_selected_weapon(sim::WeaponType::Railgun);

        if (key == sf::Keyboard::Comma || key == sf::Keyboard::Subtract) {
            if (time_warp_index > 0) {
                time_warp_index--;
            }

            show_status("Warp: " + fixed(time_warp_values[time_warp_index], 2) + "x");
        }

        if (key == sf::Keyboard::Period || key == sf::Keyboard::Add) {
            if (time_warp_index + 1 < time_warp_values.size()) {
                time_warp_index++;
            }

            show_status("Warp: " + fixed(time_warp_values[time_warp_index], 2) + "x");
        }

        if (key == sf::Keyboard::Space && !paused) {
            const sim::FireResult result = simulation_state.try_fire(simulation_state.selected_weapon());
            if (!result.success) show_status(result.error);
            if (result.missile_id) {
                missile_panel_hidden = false;
            }
        }
        if (key == sf::Keyboard::Tab) {
            simulation_state.cycle_active_spacecraft();
            follow_ship();
            show_status(std::string("Активный корабль: ") + class_name(
                simulation_state.active_spacecraft().spacecraft_class));
        }
        if (key == sf::Keyboard::F) {
            const sim::DockingResult result = simulation_state.try_toggle_docking();
            if (!result.error.empty()) show_status(result.error);
            else if (result.success) show_status(result.docked
                ? "Стыковка выполнена" : "Отстыковка выполнена");
        }
        if (key == sf::Keyboard::O) {
            camera.follow_station(simulation_state.station().structural_origin());
            show_status("Камера: СТАНЦИЯ");
        }

        if (key == sf::Keyboard::Home) follow_ship();
        if (key == sf::Keyboard::C) {
            if (camera.mode == CameraMode::FollowShip) camera.enter_free_mode();
            else follow_ship();
        }
        if (key == sf::Keyboard::P) paused = !paused;
        if (key == sf::Keyboard::F1) diagnostics_visible = !diagnostics_visible;
        if (key == sf::Keyboard::H) help_visible = !help_visible;
        if (key == sf::Keyboard::M) missile_panel_hidden = !missile_panel_hidden;
        if (key == sf::Keyboard::G) simulation_state.toggle_pan_gravity();
        if (key == sf::Keyboard::K) {
            simulation_state.toggle_stationkeeping();
            show_status(simulation_state.stationkeeping_enabled()
                ? "Stationkeeping включён"
                : "Stationkeeping отключён");
        }
        if (key == sf::Keyboard::R || key == sf::Keyboard::N) {
            const std::uint32_t seed = key == sf::Keyboard::R
                ? simulation_state.seed() : std::random_device{}();
            simulation_state.reset(seed);
            particles.clear();
            follow_ship();
            show_status("Сцена создана, seed " + std::to_string(seed));
        }
    }

    // Показывает временное сообщение
    void show_status(const std::string& text) {
        status_message = text;
        status_timer = 2.8;
    }

    // Рисует UTF-8 текст
    void draw_text(const std::string& text, float x, float y, float size,
                  sf::Color color = sf::Color(210, 220, 235)) {
        if (!font_loaded) return;
        sf::Text drawable;
        drawable.setFont(font);
        drawable.setString(utf8(text));
        drawable.setCharacterSize(static_cast<unsigned>(size));
        drawable.setFillColor(color);
        drawable.setPosition(x, y);
        window.draw(drawable);
    }

    // Рисует панель интерфейса
    void draw_panel(float x, float y, float width, float height, sf::Color color) {
        sf::RectangleShape panel({width, height});
        panel.setPosition(x, y);
        panel.setFillColor(color);
        panel.setOutlineThickness(1.0f);
        panel.setOutlineColor(sf::Color(60, 105, 135, 190));
        window.draw(panel);
    }

    // Рисует один кадр
    void render() {
        // HUD рисуется поверх игрового мира
        window.clear(sf::Color(4, 7, 16));
        draw_stars();
        draw_saturn();
        draw_station();
        draw_asteroids();
        draw_missiles();
        draw_projectiles();
        draw_effect_particles();
        draw_spacecrafts();
        draw_lock_range();
        if (diagnostics_visible) {
            draw_debug_world_overlay();
        }
        draw_radar();
        draw_hud();
        draw_missile_panel();
        window.display();
    }

    // Рисует звездный фон
    void draw_stars() {
        const sf::Vector2u size = window.getSize();
        for (const auto& star : stars) {
            sf::CircleShape shape(star.brightness > 0.8f ? 1.15f : 0.65f);
            shape.setPosition(star.x * size.x, star.y * size.y);
            const sf::Uint8 light = static_cast<sf::Uint8>(120 + star.brightness * 135);
            shape.setFillColor(sf::Color(light, light, std::min(255, light + 12)));
            window.draw(shape);
        }
    }

    // Рисует Сатурн, Пан и кольца
    void draw_saturn() {
        const auto& sources = simulation_state.gravity_sources_value();

        for (std::size_t i = 0; i < sources.size(); ++i) {
            const auto& source = sources[i];
            const sf::Vector2f center = world_to_screen(source.position);
            const float radius = static_cast<float>(source.radius * zoom);

            if (radius >= 3.0f && radius <= 2'000'000.0f) {
                sf::CircleShape body(radius, 96);
                body.setOrigin(radius, radius);
                body.setPosition(center);
                body.setFillColor(i == 0
                    ? sf::Color(202, 174, 120)
                    : sf::Color(165, 145, 112));
                window.draw(body);
            } else {
                sf::CircleShape marker(i == 0 ? 8.0f : 4.0f, 32);
                marker.setOrigin(marker.getRadius(), marker.getRadius());
                marker.setPosition(center);
                marker.setFillColor(i == 0
                    ? sf::Color(225, 190, 125)
                    : sf::Color(190, 170, 135));
                window.draw(marker);
            }

            draw_text(
                i == 0 ? "САТУРН" : "ПАН",
                center.x + std::max(8.0f, radius + 7.0f),
                center.y - 18.0f,
                14.0f * ui_scale(),
                i == 0 ? sf::Color(240, 210, 155) : sf::Color(205, 195, 170)
            );
        }

        if (sources.empty()) return;

        const sf::Vector2f center = world_to_screen(sources[0].position);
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

    // Рисует спрайт или запасной корпус
    void draw_texture_sprite(const sf::Texture& texture, bool loaded, const sim::Vec2& position,
                           double angle, double length, double width, sf::Color fallback,
                           bool preserve_aspect = false,
                           sf::Color tint = sf::Color::White) {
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
    void draw_station() {
        const auto& station = simulation_state.station();
        const sim::Vec2 structural_origin = station.structural_origin();
        const sf::Vector2f center = world_to_screen(structural_origin);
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
        draw_texture_sprite(station_texture, station_loaded, structural_origin,
                          station.body.angle, station.width, station.height,
                          sf::Color(75, 86, 99), true);

        const sim::DockingSolution solution = simulation_state.docking_solution();
        for (const auto& port : station.ports) {
            const sf::Vector2f point = world_to_screen(station.world_point(port.local_position));
            const sim::Vec2 world_normal = station.world_direction(port.outward_normal);
            const sf::Vector2f end = world_to_screen(station.world_point(port.local_position)
                + world_normal * 35.0);
            sf::Color color = port.occupied_ship ? sf::Color(255, 165, 60) : sf::Color(90, 220, 180);
            if (solution.has_port && solution.port_id == port.id) {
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

    // Рисует крест в мировой точке
    void draw_debug_cross(
        const sim::Vec2& position,
        sf::Color color,
        float half_size = 5.0f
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
    void draw_debug_circle(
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
    void draw_debug_docking_corridors() {
        const sim::OrbitalStation& station = simulation_state.station();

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

    // Рисует диагностику станции
    void draw_debug_station_geometry() {
        const sim::OrbitalStation& station = simulation_state.station();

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
        draw_debug_docking_corridors();
    }

    // Рисует коллайдеры объектов
    void draw_debug_entity_colliders() {
        for (const sim::Spacecraft& ship : simulation_state.spacecrafts()) {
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
            const sf::Color color = asteroid.motion == sim::AsteroidMotion::Static
                ? sf::Color(185, 195, 195, 210)
                : asteroid.motion == sim::AsteroidMotion::Inertial
                    ? sf::Color(255, 190, 85, 210)
                    : sf::Color(90, 185, 255, 210);

            draw_debug_circle(asteroid.body.position, asteroid.radius, color);
        }

        for (const sim::Missile& missile : simulation_state.missiles()) {
            draw_debug_circle(
                missile.body.position,
                missile.collision_radius,
                sf::Color(255, 70, 210, 230)
            );
        }

        for (const sim::Projectile& projectile : simulation_state.projectiles()) {
            draw_debug_circle(
                projectile.body.position,
                projectile.radius,
                sf::Color(245, 245, 245, 230)
            );
        }
    }

    // Рисует стрелку физического вектора
    void draw_debug_arrow(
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
    void draw_debug_velocity_vectors() {
        std::optional<sim::Vec2> position;
        std::optional<sim::Vec2> velocity;

        if (camera.mode == CameraMode::FollowShip) {
            position = simulation_state.active_spacecraft().body.position;
            velocity = simulation_state.active_spacecraft().body.velocity;
        } else if (camera.mode == CameraMode::FollowMissile
            && camera.followed_missile) {
            const sim::Missile* missile = simulation_state.find_missile(
                *camera.followed_missile
            );

            if (missile) {
                position = missile->body.position;
                velocity = missile->body.velocity;
            }
        } else if (camera.mode == CameraMode::FollowStation) {
            position = simulation_state.station().structural_origin();
            velocity = simulation_state.station().body.velocity;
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
            - simulation_state.circular_orbit_velocity_at(*position);

        draw_debug_arrow(
            *position,
            relative_velocity,
            90.0f,
            sf::Color(255, 220, 70),
            "Δv круг " + engineering(relative_velocity.length(), "m/s")
        );
    }

    // Рисует диагностический слой F1
    void draw_debug_world_overlay() {
        for (const sim::GravitySource& source
             : simulation_state.gravity_sources_value()) {
            draw_debug_circle(
                source.position,
                source.radius,
                sf::Color(255, 75, 75, 210)
            );
        }

        draw_debug_station_geometry();
        draw_debug_entity_colliders();
        draw_debug_velocity_vectors();
    }

    // Строит неровный контур астероида
    std::vector<sf::Vector2f> asteroid_points(const sim::Asteroid& asteroid) const {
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
    void draw_asteroids() {
        for (const auto& asteroid : simulation_state.asteroids()) {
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
    void draw_missiles() {
        for (const auto& missile : simulation_state.missiles()) {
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
    void draw_projectiles() {
        for (const auto& projectile : simulation_state.projectiles()) {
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
    void draw_effect_particles() {
        for (const auto& particle : particles) {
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
    void draw_engine_effects(const sim::Spacecraft& ship) {
        const bool medium = ship.spacecraft_class == sim::SpacecraftClass::MediumCruiser;
        const bool battleship = ship.spacecraft_class == sim::SpacecraftClass::HeavyBattleship;
        const bool detailed_sprite = battleship
            ? battleship_loaded
            : medium ? cruiser_loaded : interceptor_loaded;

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
    void draw_spacecrafts() {
        for (const auto& ship : simulation_state.spacecrafts()) {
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
    void draw_lock_range() {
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

    // Возвращает границы панели РЛС
    sf::FloatRect radar_bounds() const {
        const float scale = ui_scale();
        const float size = 300.0f * scale;

        return {static_cast<float>(window.getSize().x) - size - 12.0f * scale, 12.0f * scale, size, size};
    }

    // Проецирует мировую точку на РЛС
    std::optional<sf::Vector2f> radar_position(const sim::Vec2& world) const {
        const double range = simulation_state.active_spacecraft().radar_range;
        const sim::Vec2 relative = world - simulation_state.active_spacecraft().body.position;

        if (relative.length_squared() > range * range) return std::nullopt;

        const sf::FloatRect bounds = radar_bounds();
        const sf::Vector2f center(bounds.left + bounds.width * 0.5f, bounds.top + bounds.height * 0.5f);
        const double scale = bounds.width * 0.46 / range;

        return sf::Vector2f(
            static_cast<float>(center.x + relative.x * scale),
            static_cast<float>(center.y - relative.y * scale)
        );
    }

    // Выбирает контакт на РЛС
    bool handle_radar_click(sf::Vector2i mouse) {
        const sf::FloatRect bounds = radar_bounds();
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        if (!bounds.contains(point)) return false;
        const sim::Asteroid* nearest = nullptr;
        float nearest_distance = 12.0f * ui_scale();
        for (const auto& asteroid : simulation_state.asteroids()) {
            const auto contact = radar_position(asteroid.body.position);
            if (!contact) continue;
            const float dx = contact->x - point.x;
            const float dy = contact->y - point.y;
            const float distance = std::sqrt(dx * dx + dy * dy);
            if (distance < nearest_distance) {
                nearest = &asteroid;
                nearest_distance = distance;
            }
        }
        if (nearest) {
            const auto result = simulation_state.select_target(nearest->id);
            show_status(result.status == sim::TargetSelectionStatus::Acquired ? "Цель захвачена с РЛС" : "Контакт вне дальности пуска");
        }
        return true;
    }

    // Рисует отметку на РЛС
    void draw_radar_blip(const sim::Vec2& world, float radius, sf::Color color) {
        const auto position = radar_position(world);
        if (!position) return;

        sf::CircleShape blip(radius * ui_scale(), 16);
        blip.setOrigin(blip.getRadius(), blip.getRadius());
        blip.setPosition(*position);
        blip.setFillColor(color);
        window.draw(blip, sf::BlendAdd);
    }

    // Рисует РЛС и ее контакты
    void draw_radar() {
        const sf::FloatRect bounds = radar_bounds();
        const sf::Vector2f center(bounds.left + bounds.width * 0.5f, bounds.top + bounds.height * 0.5f);
        const float radius = bounds.width * 0.47f;
        sf::CircleShape screen(radius, 96);
        screen.setOrigin(radius, radius);
        screen.setPosition(center);
        screen.setFillColor(sf::Color(5, 26, 22, 225));
        screen.setOutlineThickness(2.0f);
        screen.setOutlineColor(sf::Color(70, 190, 130));
        window.draw(screen);
        for (int i = 1; i <= 4; ++i) {
            sf::CircleShape ring(radius * i / 4.0f, 72);
            ring.setOrigin(ring.getRadius(), ring.getRadius());
            ring.setPosition(center);
            ring.setFillColor(sf::Color::Transparent);
            ring.setOutlineThickness(1.0f);
            ring.setOutlineColor(sf::Color(55, 150, 105, 65));
            window.draw(ring);
        }
        const double scan = visual_time * 1.8;
        for (int i = 14; i >= 0; --i) {
            const double angle = scan - i * 0.04;
            const sf::Vertex ray[]{sf::Vertex(center, sf::Color(60, 255, 155, 12)),
                sf::Vertex({center.x + static_cast<float>(std::cos(angle) * radius),
                            center.y + static_cast<float>(std::sin(angle) * radius)},
                           sf::Color(60, 255, 155, static_cast<sf::Uint8>(35 + (14 - i) * 8)))};
            window.draw(ray, 2, sf::Lines, sf::BlendAdd);
        }

        draw_radar_blip(simulation_state.station().body.position, 5.0f, sf::Color(180, 130, 255));
        for (const auto& port : simulation_state.station().ports) {
            if (port.occupied_ship) {
                draw_radar_blip(simulation_state.station().world_point(port.local_position), 2.0f, sf::Color(255, 165, 65));
            }
        }
        for (const auto& ship : simulation_state.spacecrafts()) {
            if (ship.id != simulation_state.active_spacecraft_id_value()) {
                draw_radar_blip(ship.body.position, 3.4f, sf::Color(105, 225, 255));
            }
        }
        for (const auto& asteroid : simulation_state.asteroids()) {
            const bool selected = simulation_state.selected_target() == asteroid.id;
            const sf::Color color = selected ? sf::Color(255, 75, 70)
                : asteroid.motion == sim::AsteroidMotion::Static ? sf::Color(155, 180, 165)
                : asteroid.motion == sim::AsteroidMotion::Inertial ? sf::Color(255, 180, 75)
                : sf::Color(75, 210, 235);
            draw_radar_blip(asteroid.body.position, selected ? 3.7f : 2.1f, color);
        }
        for (const auto& missile : simulation_state.missiles()) {
            draw_radar_blip(missile.body.position, 1.8f, sf::Color(90, 230, 255));
        }
        for (const auto& projectile : simulation_state.projectiles()) {
            draw_radar_blip(projectile.body.position, 1.3f, sf::Color(235, 250, 255));
        }
        sf::ConvexShape own(3);
        own.setPoint(0, {center.x + 7.0f * ui_scale(), center.y});
        own.setPoint(1, {center.x - 5.0f * ui_scale(), center.y - 5.0f * ui_scale()});
        own.setPoint(2, {center.x - 5.0f * ui_scale(), center.y + 5.0f * ui_scale()});
        own.setFillColor(sf::Color(120, 255, 185));
        window.draw(own);
        draw_text("РЛС " + fixed(simulation_state.active_spacecraft().radar_range / 1'000.0, 0)
                 + " км", bounds.left + 9.0f * ui_scale(), bounds.top + 7.0f * ui_scale(),
                 14.0f * ui_scale(), sf::Color(120, 245, 180));
    }

    // Возвращает имя режима камеры
    std::string camera_label() const {
        if (camera.mode == CameraMode::FollowShip) return "КОРАБЛЬ";
        if (camera.mode == CameraMode::FollowStation) return "СТАНЦИЯ";
        if (camera.mode == CameraMode::FollowMissile) return "РАКЕТА";
        return "СВОБОДНАЯ";
    }

    // Рисует телеметрию станции
    void draw_station_hud() {
        const sim::OrbitalStation& station = simulation_state.station();
        const sim::StationTelemetry& telemetry = simulation_state.station_telemetry_value();
        const sim::Spacecraft& active_ship = simulation_state.active_spacecraft();
        const float scale = ui_scale();
        const float x = 12.0f * scale;
        const float y = 12.0f * scale;
        const float width = 445.0f * scale;
        const float height = 279.0f * scale;

        draw_panel(x, y, width, height, sf::Color(9, 15, 28, 225));

        const auto line = [&](const std::string& text, int index, sf::Color color) {
            draw_text(text, x + 12.0f * scale, y + (10.0f + index * 23.0f) * scale, 15.0f * scale, color);
        };

        line("ОРБИТАЛЬНАЯ СТАНЦИЯ — КАМЕРА [O]", 0, sf::Color(120, 225, 255));
        line("Масса комплекса: " + fixed(station.body.mass / 1.0e9, 3) + " млн т", 1, sf::Color(210, 220, 235));
        line("Топливо коррекции: " + fixed(station.stationkeeping_fuel_mass / 1.0e9, 3) + " млн т", 2, sf::Color(210, 220, 235));
        line("Абсолютная скорость: " + fixed(station.body.velocity.length(), 2) + " м/с", 3, sf::Color(210, 220, 235));
        line("Угол / ω: " + fixed(station.body.angle * 180.0 / sim::constants::pi, 3) + "° / "
            + fixed(station.body.angular_velocity * 180.0  / sim::constants::pi, 4) + "°/с", 4, sf::Color(210, 220, 235));
        line("Stationkeeping: "
             + std::string(stationkeeping_name(telemetry.stationkeeping_state)),
             5, telemetry.stationkeeping_state == sim::StationkeepingState::Correcting
             ? sf::Color(255, 210, 90) : sf::Color(120, 235, 155));
        line("Орбита a/e: " + fixed(telemetry.orbit.semi_major_axis / 1.0e3, 3)
             + " км / " + fixed(telemetry.orbit.eccentricity, 8),
             6, sf::Color(210, 220, 235));
        line("Стабилизация: " + engineering(
                 telemetry.attitude_control_torque, "N·m"
             ) + " / " + fixed(telemetry.attitude_control_mass_flow, 3)
             + " кг/с", 7, sf::Color(180, 205, 235));
        line("Активный корабль: " + std::string(class_name(active_ship.spacecraft_class)),
             8, sf::Color(165, 185, 210));
        line("Home — корабль, Tab — сменить управление, K — коррекция",
             9, sf::Color(155, 175, 200));

        if (diagnostics_visible) draw_diagnostics();
        if (help_visible) draw_help();
        if (paused) draw_centered("ПАУЗА", sf::Color(255, 220, 90));
        if (!active_ship.alive()) {
            draw_centered("КОРАБЛЬ УНИЧТОЖЕН — TAB ИЛИ R", sf::Color(255, 85, 65));
        }

        if (status_timer > 0.0) {
            draw_text(
                status_message,
                x + width + 12.0f * scale,
                y,
                16.0f * scale,
                sf::Color(255, 215, 95)
            );
        }
    }

    // Рисует HUD корабля
    void draw_hud() {
        if (camera.mode == CameraMode::FollowStation) {
            draw_station_hud();
            return;
        }

        const auto& ship = simulation_state.active_spacecraft();
        const float scale = ui_scale();
        const float x = 12.0f * scale;
        const float y = 12.0f * scale;
        const float width = 430.0f * scale;
        const float height = 345.0f * scale;
        draw_panel(x, y, width, height, sf::Color(9, 15, 28, 225));
        const auto line = [&](const std::string& text, int index, sf::Color color = sf::Color(210, 220, 235)) {
            draw_text(text, x + 12.0f * scale, y + (10.0f + index * 23.0f) * scale,
                     15.0f * scale, color);
        };
        line(std::string(class_name(ship.spacecraft_class)) + "  [TAB]", 0, sf::Color(105, 215, 255));
        line("HP: " + fixed(ship.hit_points, 0) + " / " + fixed(ship.maximum_hit_points, 0), 1,
             ship.hit_points > ship.maximum_hit_points * 0.3 ? sf::Color(130, 235, 145)
                                                          : sf::Color(255, 90, 90));
        line("Масса: " + fixed(ship.total_mass() / 1000.0, 2) + " т", 2);
        line("Топливо: " + fixed(ship.fuel_mass / 1000.0, 2) + " / "
             + fixed(ship.maximum_fuel_mass / 1000.0, 2) + " т", 3);
        const double displayed_speed = ship.body.velocity.length();
        const sim::Vec2 circular_velocity = simulation_state.circular_orbit_velocity_at(
            ship.body.position
        );
        const double circular_speed = circular_velocity.length();
        const double circular_error = (
            ship.body.velocity - circular_velocity
        ).length();
        line("Абсолютная скорость: " + fixed(displayed_speed, 1) + " м/с", 4);
        line("Боезапас: STD " + std::to_string(ship.standard_ammo)
             + "  HOM " + std::to_string(ship.homing_ammo)
             + (ship.spacecraft_class != sim::SpacecraftClass::Interceptor
                ? "  RG " + std::to_string(ship.railgun_ammo) : ""), 5);
        line(std::string("Оружие [1/2/3]: ") + weapon_name(ship.selected_weapon), 6,
             ship.selected_weapon == sim::WeaponType::Railgun ? sf::Color(170, 220, 255)
             : ship.selected_weapon == sim::WeaponType::HomingMissile ? sf::Color(65, 235, 255)
                                                                      : sf::Color(255, 205, 75));
        std::string target = "Цель: нет";
        if (simulation_state.selected_target()) target = "Цель #" + std::to_string(*simulation_state.selected_target())
            + "  " + fixed(simulation_state.selected_target_distance() / 1000.0, 2) + " км  "
            + (simulation_state.selected_target_in_range() ? "LOCKED" : "OUT OF RANGE");
        line(target, 7, simulation_state.selected_target_in_range() ? sf::Color(70, 225, 255)
                                                            : sf::Color(180, 175, 160));
        const sim::DockingSolution docking = simulation_state.docking_solution();
        if (ship.docked()) {
            line("СТЫКОВКА: ЗАФИКСИРОВАН", 8, sf::Color(80, 245, 135));
        } else if (docking.has_port) {
            const bool capture_zone = docking.distance <= 250.0
                && docking.relative_speed <= 25.0
                && docking.relative_angular_speed <= 20.0
                    * sim::constants::pi / 180.0
                && docking.orientation_error <= 75.0 * sim::constants::pi / 180.0;
            std::string docking_text = "Док " + std::to_string(docking.port_id)
                + ": D " + fixed(docking.distance, 0) + "м  V "
                + fixed(docking.relative_speed, 1) + "  A "
                + fixed(docking.orientation_error * 180.0 / sim::constants::pi, 1)
                + "°  ω " + fixed(docking.relative_angular_speed * 180.0
                / sim::constants::pi, 1) + "°/с";
            if (ship.docking_assist_port) docking_text += "  SOFT CAPTURE";
            else if (capture_zone) docking_text += "  [F] ЗАХВАТ";
            line(docking_text, 8, docking.can_dock ? sf::Color(80, 245, 135)
                : capture_zone ? sf::Color(80, 220, 255) : sf::Color(245, 195, 75));
        } else line("Совместимый свободный док: нет", 8);
        line("Vкруг: " + fixed(circular_speed, 1) + " м/с  Δv: "
             + fixed(circular_error, 2) + " м/с", 9);
        line("Warp: " + fixed(time_warp_values[time_warp_index], 2) + "x  T: "
             + fixed(simulation_state.time(), 1) + " с", 10,
             sf::Color(120, 225, 255));
        line("Камера: " + camera_label() + "  Счёт: "
             + std::to_string(simulation_state.score()), 11);
        line("W/Q/E тяга, S реверс, Space огонь, F стыковка, K коррекция", 12,
             sf::Color(155, 175, 200));
        line("Home корабль, O станция, C свободная камера, ,/. warp, H помощь", 13,
             sf::Color(155, 175, 200));

        if (diagnostics_visible) draw_diagnostics();
        if (help_visible) draw_help();
        if (paused) draw_centered("ПАУЗА", sf::Color(255, 220, 90));
        if (!ship.alive()) draw_centered("КОРАБЛЬ УНИЧТОЖЕН — TAB ИЛИ R",
                                        sf::Color(255, 85, 65));
        if (status_timer > 0.0) {
            draw_text(status_message, x + width + 12.0f * scale, y, 16.0f * scale,
                     sf::Color(255, 215, 95));
        }
    }

    // Рисует панель диагностики
    void draw_diagnostics() {
        const float scale = ui_scale();
        const float width = 430.0f * scale;
        const float x = window.getSize().x - width - 12.0f * scale;
        const float y = 322.0f * scale;
        draw_panel(x, y, width, 350.0f * scale, sf::Color(8, 14, 27, 230));
        const auto& t = simulation_state.telemetry();
        const auto& st = simulation_state.station_telemetry_value();
        const double stationkeeping_acceleration = st.stationkeeping_force.length()
            / std::max(simulation_state.station().body.mass, 1.0);
        const std::array<std::string, 12> lines{{
            "F1 — ДИАГНОСТИКА",
            "Сила: " + engineering(t.net_force.length(), "N"),
            "Ускорение: " + fixed(t.acceleration.length(), 5) + " м/с²",
            "Момент: " + engineering(t.net_torque, "N·m"),
            "Тяга W/Q/E/S: " + fixed(t.central_thrust / 1000.0, 0) + "/"
                + fixed(t.left_thrust / 1000.0, 0) + "/" + fixed(t.right_thrust / 1000.0, 0)
                + "/" + fixed(t.retro_thrust / 1000.0, 0) + " кН",
            "Δg Сатурн/Пан: " + fixed(t.saturn_acceleration.length(), 7) + " / "
                + fixed(t.pan_acceleration.length(), 10) + " м/с²",
            "Stationkeeping: " + std::string(stationkeeping_name(st.stationkeeping_state))
                + "  a=" + fixed(stationkeeping_acceleration, 6) + " м/с²",
            "Тяга/расход: " + engineering(st.stationkeeping_force.length(), "N")
                + " / " + fixed(st.stationkeeping_mass_flow, 3) + " кг/с",
            "Ориентация: " + engineering(st.attitude_control_torque, "N·m")
                + " / " + fixed(st.attitude_control_mass_flow, 3) + " кг/с",
            "Топливо коррекции: "
                + fixed(simulation_state.station().stationkeeping_fuel_mass / 1.0e6, 2)
                + " тыс. т",
            "Орбита a/e: " + fixed(st.orbit.semi_major_axis / 1.0e3, 3)
                + " км / " + fixed(st.orbit.eccentricity, 8),
            "Объекты A/M/P: " + std::to_string(simulation_state.asteroids().size()) + "/"
                + std::to_string(simulation_state.missiles().size()) + "/"
                + std::to_string(simulation_state.projectiles().size()) + "  FPS " + fixed(frames_per_second, 0)
        }};
        for (std::size_t i = 0; i < lines.size(); ++i) {
            draw_text(lines[i], x + 12.0f * scale, y + (8.0f + i * 25.0f) * scale,
                     14.0f * scale, i == 0 ? sf::Color(110, 215, 255)
                                                               : sf::Color(205, 215, 230));
        }
    }

    // Рисует памятку по управлению
    void draw_help() {
        const float scale = ui_scale();
        const float width = 690.0f * scale;
        const float height = 315.0f * scale;
        const float x = (window.getSize().x - width) * 0.5f;
        const float y = (window.getSize().y - height) * 0.5f;
        draw_panel(x, y, width, height, sf::Color(6, 12, 24, 245));
        const std::array<std::string, 11> lines{{
            "УПРАВЛЕНИЕ", "W — основные; Q/E — боковые; S — слабый реверс тех же кормовых двигателей",
            "A/D — отклонение центрального сопла перехватчика или линкора",
            "1/2/3 — STD/HOMING/RAILGUN; Space — огонь",
            "ЛКМ — цель; цель можно выбрать непосредственно на РЛС",
            "Tab — сменить корабль; войдите кормой в коридор и F — мягкий захват",
            "Home — корабль; O — станция; C — свободная камера",
            "ПКМ/стрелки — перемещение; колесо — масштаб; M — панель ракет",
            ",/. или Numpad -/+ — warp 0.25x/1x/5x/20x/100x",
            "K — stationkeeping; P — пауза; R — seed; N — новая сцена",
            "F1 — телеметрия; H — закрыть помощь"
        }};
        for (std::size_t i = 0; i < lines.size(); ++i) {
            draw_text(lines[i], x + 16.0f * scale, y + (10.0f + i * 26.0f) * scale,
                     (i == 0 ? 19.0f : 14.0f) * scale,
                     i == 0 ? sf::Color(105, 215, 255) : sf::Color(205, 215, 230));
        }
    }

    // Рисует сообщение по центру
    void draw_centered(const std::string& text, sf::Color color) {
        if (!font_loaded) return;
        sf::Text drawable;
        drawable.setFont(font);
        drawable.setString(utf8(text));
        drawable.setCharacterSize(static_cast<unsigned>(26 * ui_scale()));
        drawable.setFillColor(color);
        const sf::FloatRect bounds = drawable.getLocalBounds();
        const sf::Vector2f center = screen_center();
        drawable.setPosition(center.x - bounds.width * 0.5f, center.y - 50.0f);
        window.draw(drawable);
    }

    // Возвращает границы панели ракет
    sf::FloatRect missile_panel_bounds() const {
        const float scale = ui_scale();
        const float width = 450.0f * scale;
        const float height = (42.0f + 24.0f * simulation_state.missiles().size()) * scale;
        const float target_x = window.getSize().x - width - 12.0f * scale;
        const float x = target_x + static_cast<float>((1.0 - missile_panel_open) * (width + 20.0));
        const float y = std::max(320.0f * scale, window.getSize().y - height - 18.0f * scale);
        return {x, y, width, height};
    }

    // Переключает камеру на выбранную ракету
    bool handle_missile_panel_click(sf::Vector2i mouse) {
        if (missile_panel_open < 0.55 || simulation_state.missiles().empty()) return false;
        const sf::FloatRect bounds = missile_panel_bounds();
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        if (!bounds.contains(point)) return false;
        const int row = static_cast<int>((point.y - bounds.top - 40.0f * ui_scale())
                                         / (24.0f * ui_scale()));
        if (row >= 0) {
            const std::size_t missile_index = static_cast<std::size_t>(row);

            if (missile_index < simulation_state.missiles().size()) {
                const auto& missile = simulation_state.missiles()[missile_index];
                camera.follow_missile(missile.id, missile.body.position);
            }
        }
        return true;
    }

    // Рисует панель активных ракет
    void draw_missile_panel() {
        if (missile_panel_open <= 0.01 || simulation_state.missiles().empty()) return;
        const float scale = ui_scale();
        const sf::FloatRect bounds = missile_panel_bounds();
        draw_panel(bounds.left, bounds.top, bounds.width, bounds.height, sf::Color(8, 15, 28, 235));
        draw_text("АКТИВНЫЕ РАКЕТЫ [M]", bounds.left + 10.0f * scale,
                 bounds.top + 8.0f * scale, 15.0f * scale,
                 sf::Color(95, 220, 255));
        for (std::size_t i = 0; i < simulation_state.missiles().size(); ++i) {
            const auto& missile = simulation_state.missiles()[i];
            const float y = bounds.top + (40.0f + i * 24.0f) * scale;
            const double initial_fuel = missile.heavy_sprite
                ? (missile.type == sim::MissileType::Homing ? 23'000.0 : 12'000.0)
                : (missile.type == sim::MissileType::Homing ? 210.0 : 130.0);
            const std::string state = missile.guidance_state == sim::GuidanceState::Tracking ? "TRACKING"
                : missile.guidance_state == sim::GuidanceState::Lost ? "LOST"
                : missile.actual_thrust > 0.0 ? "BOOST" : "BALLISTIC";
            const std::string line = "#" + std::to_string(missile.id)
                + (missile.type == sim::MissileType::Homing ? " HOM" : " STD")
                + " F:" + fixed(100.0 * missile.fuel_mass / initial_fuel, 0) + "% V:"
                + fixed(missile.body.velocity.length(), 0) + " T:" + fixed(missile.age, 1)
                + " ->" + (missile.target ? std::to_string(*missile.target) : "-") + " " + state;
            draw_text(line, bounds.left + 9.0f * scale, y,
                     12.0f * scale, sf::Color(205, 220, 230));
        }
    }

    sf::RenderWindow window;
    sim::Simulation simulation_state;
    CameraController camera;
    sf::Font font;
    sf::Texture interceptor_texture;
    sf::Texture cruiser_texture;
    sf::Texture battleship_texture;
    sf::Texture station_texture;
    sf::Texture standard_missile_texture;
    sf::Texture homing_missile_texture;
    sf::Texture heavy_standard_missile_texture;
    sf::Texture heavy_homing_missile_texture;
    bool font_loaded{false};
    bool interceptor_loaded{false};
    bool cruiser_loaded{false};
    bool battleship_loaded{false};
    bool station_loaded{false};
    bool standard_missile_loaded{false};
    bool homing_missile_loaded{false};
    bool heavy_standard_missile_loaded{false};
    bool heavy_homing_missile_loaded{false};
    bool paused{false};
    bool diagnostics_visible{false};
    bool help_visible{false};
    bool dragging_camera{false};
    bool missile_panel_hidden{false};
    sf::Vector2i last_mouse_position{};
    double zoom{1.0};
    const double minimum_zoom{2.0e-6};
    const double maximum_zoom{7.0};
    const std::array<double, 5> time_warp_values{{0.25, 1.0, 5.0, 20.0, 100.0}};
    std::size_t time_warp_index{1};
    const int maximum_steps_per_frame{900};
    double visual_time{0.0};
    double frames_per_second{0.0};
    double status_timer{0.0};
    double missile_panel_open{0.0};
    std::string status_message;
    std::vector<Star> stars;
    std::vector<EffectParticle> particles;
    std::mt19937 effect_random{0x51A7u};
    std::uniform_real_distribution<double> effect_unit{0.0, 1.0};
    std::uniform_real_distribution<double> effect_angle{0.0, 2.0 * sim::constants::pi};
};

// Запускает приложение и обрабатывает ошибки
int main() {
    try {
        Application application;
        return application.run();
    } catch (const std::exception& error) {
        std::cerr << "Fatal error: " << error.what() << '\n';
        return 1;
    }
}
