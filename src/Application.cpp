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
#include <utility>

namespace {

sf::String utf8(const std::string& value) {
    return sf::String::fromUtf8(value.begin(), value.end());
}

std::string fixed(double value, int precision = 1) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

std::string engineering(double value, const char* unit) {
    const double absolute = std::abs(value);
    if (absolute >= 1e9) return fixed(value / 1e9, 2) + " G" + unit;
    if (absolute >= 1e6) return fixed(value / 1e6, 2) + " M" + unit;
    if (absolute >= 1e3) return fixed(value / 1e3, 2) + " k" + unit;
    return fixed(value, 2) + " " + unit;
}

const char* weaponName(sim::WeaponType weapon) {
    if (weapon == sim::WeaponType::StandardMissile) return "STD MISSILE";
    if (weapon == sim::WeaponType::HomingMissile) return "HOMING";
    return "RAILGUN";
}

const char* className(sim::SpacecraftClass type) {
    return type == sim::SpacecraftClass::Interceptor ? "INTERCEPTOR" : "HEAVY CRUISER";
}

} // namespace

class Application {
public:
    Application()
        : window_(sf::VideoMode(1280, 720), utf8("Орбитальный комплекс — симулятор"),
                  sf::Style::Default), simulation_(42) {
        window_.setVerticalSyncEnabled(true);
        loadAssets();
        createStars();
        followShip();
    }

    int run() {
        sf::Clock clock;
        double accumulator = 0.0;
        while (window_.isOpen()) {
            const double frameTime = std::min(0.25, static_cast<double>(clock.restart().asSeconds()));
            fps_ = fps_ <= 0.0 ? 1.0 / std::max(frameTime, 1e-6)
                : fps_ * 0.92 + (1.0 / std::max(frameTime, 1e-6)) * 0.08;
            processEvents();
            if (!paused_) {
                accumulator += frameTime;
                const sim::ControlState controls = readControls();
                while (accumulator >= sim::constants::fixedTimeStep) {
                    simulation_.step(sim::constants::fixedTimeStep, controls);
                    accumulator -= sim::constants::fixedTimeStep;
                }
            } else {
                accumulator = 0.0;
            }
            visualTime_ += frameTime;
            statusTimer_ = std::max(0.0, statusTimer_ - frameTime);
            updateCamera(frameTime);
            simulation_.maintainAsteroidField(camera_.position, visibleWorldRadius());
            updateEffects(frameTime);
            const bool shouldShowPanel = !simulation_.missiles().empty() && !missilePanelHidden_;
            missilePanelOpen_ = sim::clamp(missilePanelOpen_
                + (shouldShowPanel ? 5.0 : -5.0) * frameTime, 0.0, 1.0);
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

    bool loadTexture(sf::Texture& texture, const std::string& name) {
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

    void loadAssets() {
        const std::array<const char*, 4> fonts{
            "assets/DejaVuSans.ttf", "C:/Windows/Fonts/segoeui.ttf",
            "C:/Windows/Fonts/arial.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
        };
        for (const char* path : fonts) {
            if (font_.loadFromFile(path)) { fontLoaded_ = true; break; }
        }
        interceptorLoaded_ = loadTexture(interceptorTexture_, "ship.png");
        cruiserLoaded_ = loadTexture(cruiserTexture_, "heavy_cruiser.png");
        stationLoaded_ = loadTexture(stationTexture_, "station.png");
        standardMissileLoaded_ = loadTexture(standardMissileTexture_, "standard_missile.png");
        homingMissileLoaded_ = loadTexture(homingMissileTexture_, "homing_missile.png");
    }

    void createStars() {
        std::mt19937 random(20260621);
        std::uniform_real_distribution<float> unit(0.0f, 1.0f);
        for (int i = 0; i < 260; ++i) stars_.push_back({unit(random), unit(random), unit(random)});
    }

    void spawnBurst(const sim::SimulationEvent& event, int count, sf::Color color,
                    double speed, double lifetime, double size) {
        for (int i = 0; i < count; ++i) {
            const double angle = effectAngle_(effectRandom_);
            const double factor = 0.25 + 0.75 * effectUnit_(effectRandom_);
            EffectParticle particle;
            particle.position = event.position;
            particle.velocity = event.velocity
                + sim::Vec2{std::cos(angle), std::sin(angle)} * (speed * factor);
            particle.lifetime = lifetime * (0.55 + 0.75 * effectUnit_(effectRandom_));
            particle.size = size * (0.45 + 0.85 * effectUnit_(effectRandom_));
            particle.color = color;
            particles_.push_back(particle);
        }
    }

    void updateEffects(double dt) {
        for (const auto& event : simulation_.consumeEvents()) {
            switch (event.type) {
                case sim::SimulationEventType::ShieldImpact:
                    spawnBurst(event, 18, sf::Color(75, 205, 255, 220),
                               45.0, 0.65, 2.8);
                    break;
                case sim::SimulationEventType::StationImpact:
                    spawnBurst(event, 38, sf::Color(255, 155, 65, 235),
                               90.0, 1.2, 4.0);
                    break;
                case sim::SimulationEventType::AsteroidDestroyed:
                    spawnBurst(event, 30, sf::Color(210, 155, 95, 235),
                               75.0, 1.0, 3.3);
                    break;
                case sim::SimulationEventType::SpacecraftDestroyed:
                    spawnBurst(event, 90, sf::Color(255, 105, 45, 245),
                               125.0, 1.8, 5.0);
                    spawnBurst(event, 38, sf::Color(175, 225, 255, 230),
                               80.0, 1.1, 3.0);
                    if (event.entityId == simulation_.activeSpacecraftId()) {
                        showStatus("Корабль уничтожен. Tab — другой корабль, R — перезапуск");
                    }
                    break;
            }
        }
        for (auto& particle : particles_) {
            particle.age += dt;
            particle.position += particle.velocity * dt;
            particle.velocity *= std::pow(0.45, dt);
        }
        particles_.erase(std::remove_if(particles_.begin(), particles_.end(),
            [](const EffectParticle& particle) { return particle.age >= particle.lifetime; }),
            particles_.end());
    }

    float uiScale() const {
        const sf::Vector2u size = window_.getSize();
        const float scale = std::min(size.x / 1280.0f, size.y / 720.0f);
        return std::max(1.0f, std::min(scale, 2.25f));
    }

    sf::Vector2f screenCenter() const {
        const sf::Vector2u size = window_.getSize();
        return {size.x * 0.5f, size.y * 0.5f};
    }

    sf::Vector2f worldToScreen(const sim::Vec2& point) const {
        const sf::Vector2f center = screenCenter();
        return {center.x + static_cast<float>((point.x - camera_.position.x) * zoom_),
                center.y - static_cast<float>((point.y - camera_.position.y) * zoom_)};
    }

    sim::Vec2 screenToWorld(sf::Vector2i point) const {
        const sf::Vector2f center = screenCenter();
        return {camera_.position.x + (point.x - center.x) / zoom_,
                camera_.position.y - (point.y - center.y) / zoom_};
    }

    double visibleWorldRadius() const {
        const sf::Vector2u size = window_.getSize();
        return 0.5 * std::sqrt(static_cast<double>(size.x) * size.x
            + static_cast<double>(size.y) * size.y) / zoom_;
    }

    void followShip() { camera_.followShip(simulation_.activeSpacecraft().body.position); }

    void updateCamera(double dt) {
        std::optional<sim::Vec2> missilePosition;
        if (camera_.mode == app::CameraMode::FollowMissile && camera_.followedMissile) {
            if (const auto* missile = simulation_.findMissile(*camera_.followedMissile)) {
                missilePosition = missile->body.position;
            }
        }
        if (camera_.updateTrackedPosition(simulation_.activeSpacecraft().body.position,
                missilePosition, simulation_.station().body.position)) {
            showStatus("Отслеживаемая ракета завершила полёт");
        }
        if (camera_.mode != app::CameraMode::Free) return;
        sim::Vec2 direction;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Left)) direction.x -= 1.0;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Right)) direction.x += 1.0;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Up)) direction.y += 1.0;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Down)) direction.y -= 1.0;
        if (direction.lengthSquared() > 0.0) {
            camera_.position += direction.normalized() * (700.0 / zoom_) * dt;
        }
    }

    sim::ControlState readControls() const {
        sim::ControlState result;
        if (!simulation_.activeSpacecraft().alive()
            || simulation_.activeSpacecraft().docked()) return result;
        result.centralEngine = sf::Keyboard::isKeyPressed(sf::Keyboard::W);
        result.leftEngine = sf::Keyboard::isKeyPressed(sf::Keyboard::Q);
        result.rightEngine = sf::Keyboard::isKeyPressed(sf::Keyboard::E);
        result.retroEngine = sf::Keyboard::isKeyPressed(sf::Keyboard::S);
        result.gimbalLeft = sf::Keyboard::isKeyPressed(sf::Keyboard::A);
        result.gimbalRight = sf::Keyboard::isKeyPressed(sf::Keyboard::D);
        return result;
    }

    void processEvents() {
        sf::Event event{};
        while (window_.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window_.close();
            if (event.type == sf::Event::Resized) {
                window_.setView(sf::View(sf::FloatRect(0.0f, 0.0f,
                    static_cast<float>(event.size.width), static_cast<float>(event.size.height))));
            }
            if (event.type == sf::Event::KeyPressed) handleKey(event.key.code);
            if (event.type == sf::Event::MouseWheelScrolled) {
                zoom_ = sim::clamp(zoom_ * std::pow(1.7, event.mouseWheelScroll.delta),
                                   minimumZoom_, maximumZoom_);
            }
            if (event.type == sf::Event::MouseButtonPressed
                && event.mouseButton.button == sf::Mouse::Left) {
                const sf::Vector2i point(event.mouseButton.x, event.mouseButton.y);
                if (!handleMissilePanelClick(point) && !handleRadarClick(point)) {
                    const auto result = simulation_.selectTarget(screenToWorld(point),
                        std::max(5.0, 18.0 / zoom_));
                    if (result.status == sim::TargetSelectionStatus::OutOfRange) {
                        showStatus("Цель вне дальности: " + fixed(result.distance / 1000.0, 2) + " км");
                    }
                }
            }
            if (event.type == sf::Event::MouseButtonPressed
                && event.mouseButton.button == sf::Mouse::Right) {
                dragging_ = true;
                lastMouse_ = {event.mouseButton.x, event.mouseButton.y};
                camera_.enterFreeMode();
            }
            if (event.type == sf::Event::MouseButtonReleased
                && event.mouseButton.button == sf::Mouse::Right) dragging_ = false;
            if (event.type == sf::Event::MouseMoved && dragging_) {
                const sf::Vector2i current(event.mouseMove.x, event.mouseMove.y);
                const sf::Vector2i delta = current - lastMouse_;
                camera_.position.x -= delta.x / zoom_;
                camera_.position.y += delta.y / zoom_;
                lastMouse_ = current;
            }
        }
    }

    void handleKey(sf::Keyboard::Key key) {
        if (key == sf::Keyboard::Escape) window_.close();
        if (key == sf::Keyboard::Num1) simulation_.setSelectedWeapon(sim::WeaponType::StandardMissile);
        if (key == sf::Keyboard::Num2) simulation_.setSelectedWeapon(sim::WeaponType::HomingMissile);
        if (key == sf::Keyboard::Num3) simulation_.setSelectedWeapon(sim::WeaponType::Railgun);
        if (key == sf::Keyboard::Space && !paused_) {
            const sim::FireResult result = simulation_.tryFire(simulation_.selectedWeapon());
            if (!result.success) showStatus(result.error);
            if (result.missileId) {
                lastLaunchedMissile_ = result.missileId;
                missilePanelHidden_ = false;
            }
        }
        if (key == sf::Keyboard::Tab) {
            simulation_.cycleActiveSpacecraft();
            followShip();
            showStatus(std::string("Активный корабль: ") + className(
                simulation_.activeSpacecraft().spacecraftClass));
        }
        if (key == sf::Keyboard::F) {
            const sim::DockingResult result = simulation_.tryToggleDocking();
            if (!result.error.empty()) showStatus(result.error);
            else if (result.success) showStatus(result.docked
                ? "Стыковка выполнена" : "Отстыковка выполнена");
        }
        if (key == sf::Keyboard::O) camera_.followStation(simulation_.station().body.position);
        if (key == sf::Keyboard::Home) followShip();
        if (key == sf::Keyboard::C) {
            if (camera_.mode == app::CameraMode::FollowShip) camera_.enterFreeMode();
            else followShip();
        }
        if (key == sf::Keyboard::P) paused_ = !paused_;
        if (key == sf::Keyboard::F1) diagnostics_ = !diagnostics_;
        if (key == sf::Keyboard::H) help_ = !help_;
        if (key == sf::Keyboard::M) missilePanelHidden_ = !missilePanelHidden_;
        if (key == sf::Keyboard::G) simulation_.togglePanGravity();
        if (key == sf::Keyboard::R || key == sf::Keyboard::N) {
            const std::uint32_t seed = key == sf::Keyboard::R
                ? simulation_.seed() : std::random_device{}();
            simulation_.reset(seed);
            particles_.clear();
            followShip();
            showStatus("Сцена создана, seed " + std::to_string(seed));
        }
    }

    void showStatus(const std::string& text) {
        status_ = text;
        statusTimer_ = 2.8;
    }

    void drawText(const std::string& text, float x, float y, unsigned size,
                  sf::Color color = sf::Color(210, 220, 235)) {
        if (!fontLoaded_) return;
        sf::Text drawable;
        drawable.setFont(font_);
        drawable.setString(utf8(text));
        drawable.setCharacterSize(size);
        drawable.setFillColor(color);
        drawable.setPosition(x, y);
        window_.draw(drawable);
    }

    void drawPanel(float x, float y, float width, float height, sf::Color color) {
        sf::RectangleShape panel({width, height});
        panel.setPosition(x, y);
        panel.setFillColor(color);
        panel.setOutlineThickness(1.0f);
        panel.setOutlineColor(sf::Color(60, 105, 135, 190));
        window_.draw(panel);
    }

    void render() {
        window_.clear(sf::Color(4, 7, 16));
        drawStars();
        drawSaturn();
        drawStation();
        drawAsteroids();
        drawMissiles();
        drawProjectiles();
        drawEffectParticles();
        drawSpacecrafts();
        drawDockingGuidance();
        drawLockRange();
        drawRadar();
        drawHud();
        drawMissilePanel();
        window_.display();
    }

    void drawStars() {
        const sf::Vector2u size = window_.getSize();
        for (const auto& star : stars_) {
            sf::CircleShape shape(star.brightness > 0.8f ? 1.15f : 0.65f);
            shape.setPosition(star.x * size.x, star.y * size.y);
            const sf::Uint8 light = static_cast<sf::Uint8>(120 + star.brightness * 135);
            shape.setFillColor(sf::Color(light, light, std::min(255, light + 12)));
            window_.draw(shape);
        }
    }

    void drawSaturn() {
        for (std::size_t i = 0; i < simulation_.gravitySources().size(); ++i) {
            const auto& source = simulation_.gravitySources()[i];
            const sf::Vector2f center = worldToScreen(source.position);
            const float radius = static_cast<float>(source.radius * zoom_);
            if (radius < 3.0f || radius > 2'000'000.0f) continue;
            sf::CircleShape body(radius, 96);
            body.setOrigin(radius, radius);
            body.setPosition(center);
            body.setFillColor(i == 0 ? sf::Color(202, 174, 120) : sf::Color(165, 145, 112));
            window_.draw(body);
        }
        if (simulation_.gravitySources().empty()) return;
        const sf::Vector2f center = worldToScreen(simulation_.gravitySources()[0].position);
        const float radius = static_cast<float>((sim::constants::aRingInnerRadius
            + sim::constants::aRingOuterRadius) * 0.5 * zoom_);
        const float thickness = static_cast<float>((sim::constants::aRingOuterRadius
            - sim::constants::aRingInnerRadius) * 0.5 * zoom_);
        if (radius > 8.0f && radius < 12'000.0f) {
            sf::CircleShape ring(radius, 256);
            ring.setOrigin(radius, radius);
            ring.setPosition(center);
            ring.setFillColor(sf::Color::Transparent);
            ring.setOutlineThickness(std::max(1.0f, thickness));
            ring.setOutlineColor(sf::Color(145, 134, 112, 100));
            window_.draw(ring);
        }
    }

    void drawTextureSprite(const sf::Texture& texture, bool loaded, const sim::Vec2& position,
                           double angle, double length, double width, sf::Color fallback,
                           bool preserveAspect = false,
                           sf::Color tint = sf::Color::White) {
        const sf::Vector2f center = worldToScreen(position);
        if (loaded && length * zoom_ >= 8.0) {
            sf::Sprite sprite(texture);
            const sf::Vector2u size = texture.getSize();
            sprite.setOrigin(size.x * 0.5f, size.y * 0.5f);
            sprite.setPosition(center);
            const float scaleX = static_cast<float>(length * zoom_ / size.x);
            const float scaleY = static_cast<float>(width * zoom_ / size.y);
            if (preserveAspect) {
                const float uniformScale = std::min(scaleX, scaleY);
                sprite.setScale(uniformScale, uniformScale);
            } else {
                sprite.setScale(scaleX, scaleY);
            }
            sprite.setRotation(static_cast<float>(-angle * 180.0 / sim::constants::pi));
            sprite.setColor(tint);
            window_.draw(sprite);
        } else {
            sf::ConvexShape shape(6);
            const std::array<sim::Vec2, 6> points{{
                {length * 0.5, 0.0}, {length * 0.1, width * 0.5},
                {-length * 0.5, width * 0.38}, {-length * 0.45, 0.0},
                {-length * 0.5, -width * 0.38}, {length * 0.1, -width * 0.5}
            }};
            for (std::size_t i = 0; i < points.size(); ++i) {
                shape.setPoint(i, worldToScreen(position + sim::rotated(points[i], angle)));
            }
            shape.setFillColor(fallback);
            shape.setOutlineThickness(1.0f);
            shape.setOutlineColor(sf::Color(190, 215, 225));
            window_.draw(shape);
        }
    }

    void drawStation() {
        const auto& station = simulation_.station();
        const sf::Vector2f center = worldToScreen(station.body.position);
        const float shield = static_cast<float>(station.shieldRadius * zoom_);
        if (shield > 4.0f && shield < 20'000.0f) {
            sf::CircleShape field(shield, 180);
            field.setOrigin(shield, shield);
            field.setPosition(center);
            field.setFillColor(sf::Color(25, 110, 205, simulation_.stationTelemetry().shieldContacts ? 20 : 9));
            field.setOutlineThickness(1.2f);
            field.setOutlineColor(sf::Color(70, 185, 255, 90));
            window_.draw(field, sf::BlendAdd);
            for (int i = 0; i < 5; ++i) {
                const float angle = static_cast<float>(visualTime_ * 0.32 + i * 1.256);
                const sf::Vector2f point(center.x + std::cos(angle) * shield,
                                         center.y + std::sin(angle) * shield);
                sf::CircleShape spark(2.0f + simulation_.stationTelemetry().shieldContacts);
                spark.setOrigin(spark.getRadius(), spark.getRadius());
                spark.setPosition(point);
                spark.setFillColor(sf::Color(80, 210, 255, 145));
                window_.draw(spark, sf::BlendAdd);
            }
        }
        drawTextureSprite(stationTexture_, stationLoaded_, station.body.position,
                          station.body.angle, station.width, station.height,
                          sf::Color(75, 86, 99), true);

        const sim::DockingSolution solution = simulation_.dockingSolution();
        for (const auto& port : station.ports) {
            const sf::Vector2f point = worldToScreen(station.worldPoint(port.localPosition));
            const sim::Vec2 worldNormal = station.worldDirection(port.outwardNormal);
            const sf::Vector2f end = worldToScreen(station.worldPoint(port.localPosition)
                + worldNormal * 35.0);
            sf::Color color = port.occupiedShip ? sf::Color(255, 165, 60) : sf::Color(90, 220, 180);
            if (solution.hasPort && solution.portId == port.id) {
                color = solution.canDock ? sf::Color(80, 255, 120) : sf::Color(255, 225, 75);
            }
            sf::CircleShape marker(std::max(2.0f, static_cast<float>(8.0 * zoom_)), 20);
            marker.setOrigin(marker.getRadius(), marker.getRadius());
            marker.setPosition(point);
            marker.setFillColor(sf::Color::Transparent);
            marker.setOutlineThickness(1.2f);
            marker.setOutlineColor(color);
            window_.draw(marker);
            const sf::Vertex line[]{sf::Vertex(point, color), sf::Vertex(end, color)};
            window_.draw(line, 2, sf::Lines);
        }
    }

    std::vector<sf::Vector2f> asteroidPoints(const sim::Asteroid& asteroid) const {
        std::vector<sf::Vector2f> result;
        std::uint32_t state = asteroid.geometrySeed;
        for (int i = 0; i < 11; ++i) {
            state = state * 1664525u + 1013904223u;
            const double radius = asteroid.radius * (0.76 + 0.24 * ((state >> 8) & 0xffff) / 65535.0);
            const double angle = 2.0 * sim::constants::pi * i / 11.0;
            result.push_back(worldToScreen(asteroid.body.position + sim::rotated(
                {std::cos(angle) * radius, std::sin(angle) * radius}, asteroid.body.angle)));
        }
        return result;
    }

    void drawAsteroids() {
        for (const auto& asteroid : simulation_.asteroids()) {
            const sf::Vector2f center = worldToScreen(asteroid.body.position);
            const float radius = static_cast<float>(asteroid.radius * zoom_);
            const sf::Vector2u size = window_.getSize();
            if (center.x < -radius || center.y < -radius
                || center.x > size.x + radius || center.y > size.y + radius) continue;
            sf::Color color = asteroid.motion == sim::AsteroidMotion::Static
                ? sf::Color(126, 128, 136) : asteroid.motion == sim::AsteroidMotion::Inertial
                ? sf::Color(158, 119, 84) : sf::Color(95, 145, 170);
            if (asteroid.shieldAffected) color = sf::Color(90, 220, 255);
            if (radius < 3.0f) {
                sf::CircleShape dot(3.0f);
                dot.setOrigin(3.0f, 3.0f);
                dot.setPosition(center);
                dot.setFillColor(color);
                window_.draw(dot);
            } else {
                const auto points = asteroidPoints(asteroid);
                sf::ConvexShape shape(points.size());
                for (std::size_t i = 0; i < points.size(); ++i) shape.setPoint(i, points[i]);
                shape.setFillColor(color);
                shape.setOutlineThickness(1.0f);
                shape.setOutlineColor(sf::Color(205, 210, 220));
                window_.draw(shape);
            }
            if (simulation_.selectedTarget() == asteroid.id) {
                sf::CircleShape lock(std::max(9.0f, radius + 6.0f), 24);
                lock.setOrigin(lock.getRadius(), lock.getRadius());
                lock.setPosition(center);
                lock.setFillColor(sf::Color::Transparent);
                lock.setOutlineThickness(1.4f);
                lock.setOutlineColor(simulation_.selectedTargetInRange()
                    ? sf::Color(70, 230, 255) : sf::Color(255, 150, 60));
                window_.draw(lock);
            }
        }
    }

    void drawMissiles() {
        for (const auto& missile : simulation_.missiles()) {
            const bool homing = missile.type == sim::MissileType::Homing;
            const sf::Texture& texture = homing ? homingMissileTexture_ : standardMissileTexture_;
            const bool loaded = homing ? homingMissileLoaded_ : standardMissileLoaded_;
            const double length = homing ? 10.0 : 8.0;
            const double width = homing ? 3.0 : 2.5;
            if (missile.actualThrust > 0.0) {
                const sim::Vec2 nozzle = missile.body.position
                    - sim::rotated({length * 0.5, 0.0}, missile.body.angle);
                const sim::Vec2 tail = nozzle - sim::rotated({10.0, 0.0}, missile.body.angle)
                    * (0.8 + 0.2 * std::sin(visualTime_ * 30.0 + missile.id));
                sf::Vertex flame[]{sf::Vertex(worldToScreen(nozzle), sf::Color::White),
                                   sf::Vertex(worldToScreen(tail), sf::Color(40, 160, 255, 40))};
                window_.draw(flame, 2, sf::Lines, sf::BlendAdd);
            }
            drawTextureSprite(texture, loaded, missile.body.position, missile.body.angle,
                              length, width, homing ? sf::Color(75, 195, 220)
                                                   : sf::Color(225, 170, 55));
        }
    }

    void drawProjectiles() {
        for (const auto& projectile : simulation_.projectiles()) {
            const sim::Vec2 tail = projectile.body.position
                - projectile.body.velocity.normalized() * 18.0;
            const sf::Vertex tracer[]{
                sf::Vertex(worldToScreen(tail), sf::Color(70, 190, 255, 40)),
                sf::Vertex(worldToScreen(projectile.body.position), sf::Color(235, 250, 255))
            };
            window_.draw(tracer, 2, sf::Lines, sf::BlendAdd);
        }
    }

    void drawEffectParticles() {
        for (const auto& particle : particles_) {
            const double remaining = sim::clamp(1.0 - particle.age / particle.lifetime, 0.0, 1.0);
            const float radius = std::max(0.8f,
                static_cast<float>(particle.size * zoom_ * (0.4 + 0.6 * remaining)));
            sf::CircleShape shape(radius, 14);
            shape.setOrigin(radius, radius);
            shape.setPosition(worldToScreen(particle.position));
            sf::Color color = particle.color;
            color.a = static_cast<sf::Uint8>(color.a * remaining);
            shape.setFillColor(color);
            window_.draw(shape, sf::BlendAdd);
        }
    }

    void drawEngineEffects(const sim::Spacecraft& ship) {
        const bool detailedSprite = ship.spacecraftClass == sim::SpacecraftClass::HeavyCruiser
            ? cruiserLoaded_ : interceptorLoaded_;
        for (const auto& engine : ship.engines) {
            const sim::Vec2 nozzleWorld = ship.body.position
                + sim::rotated(engine.localPosition, ship.body.angle);
            const bool cruiser = ship.spacecraftClass == sim::SpacecraftClass::HeavyCruiser;
            const bool mainEngine = engine.role == sim::EngineRole::Main;
            const double apertureRadius = cruiser ? (mainEngine ? 5.8 : 3.8)
                                                   : (mainEngine ? 1.7 : 1.05);
            if (diagnostics_ || !detailedSprite) {
                const float nozzleRadius = std::max(1.2f,
                    static_cast<float>(apertureRadius * zoom_));
                sf::CircleShape nozzle(nozzleRadius, 24);
                nozzle.setOrigin(nozzleRadius, nozzleRadius);
                nozzle.setPosition(worldToScreen(nozzleWorld));
                nozzle.setFillColor(sf::Color(25, 31, 38, 185));
                nozzle.setOutlineThickness(1.0f);
                nozzle.setOutlineColor(diagnostics_ ? sf::Color(80, 225, 255, 190)
                                                    : sf::Color(115, 135, 145));
                window_.draw(nozzle);
            }
            if (engine.actualThrust <= 0.0) continue;

            const double fullReverseThrust = engine.maximumThrust * engine.reverseThrustFactor;
            const double throttle = engine.reversing
                ? engine.actualThrust / std::max(fullReverseThrust, 1.0)
                : engine.actualThrust / engine.maximumThrust;
            const double pulse = 0.90 + 0.10 * std::sin(
                visualTime_ * 34.0 + engine.localPosition.y * 0.37);
            const double flameLength = (engine.reversing
                ? (cruiser ? 30.0 : 9.0)
                : (cruiser ? (mainEngine ? 82.0 : 58.0) : (mainEngine ? 25.0 : 18.0)))
                * throttle * pulse;
            const double flameWidth = apertureRadius
                * (engine.reversing ? 0.75 : 1.65) * (0.75 + 0.25 * throttle);
            const double exhaustAngle = engine.reversing
                ? ship.body.angle + (engine.localPosition.y >= 0.0 ? 72.0 : -72.0)
                    * sim::constants::pi / 180.0
                : ship.body.angle + engine.gimbalAngle + sim::constants::pi;
            const sim::Vec2 exhaustDirection = sim::rotated({1.0, 0.0}, exhaustAngle);
            const sim::Vec2 side = sim::perpendicular(exhaustDirection);

            auto drawCone = [&](double lengthScale, double widthScale, sf::Color color) {
                sf::ConvexShape cone(3);
                cone.setPoint(0, worldToScreen(nozzleWorld + side * (flameWidth * widthScale)));
                cone.setPoint(1, worldToScreen(nozzleWorld
                    + exhaustDirection * (flameLength * lengthScale)));
                cone.setPoint(2, worldToScreen(nozzleWorld - side * (flameWidth * widthScale)));
                cone.setFillColor(color);
                window_.draw(cone, sf::BlendAdd);
            };
            drawCone(1.15, 1.35, engine.reversing
                ? sf::Color(255, 125, 55, 75) : sf::Color(35, 120, 255, 105));
            drawCone(0.88, 0.82, engine.reversing
                ? sf::Color(255, 190, 95, 155) : sf::Color(80, 200, 255, 175));
            drawCone(0.58, 0.34, sf::Color(225, 250, 255, 235));

            const float glowRadius = std::max(1.0f,
                static_cast<float>(flameWidth * zoom_ * 0.8));
            sf::CircleShape glow(glowRadius, 20);
            glow.setOrigin(glowRadius, glowRadius);
            glow.setPosition(worldToScreen(nozzleWorld));
            glow.setFillColor(engine.reversing ? sf::Color(255, 155, 80, 150)
                                               : sf::Color(135, 225, 255, 180));
            window_.draw(glow, sf::BlendAdd);

            for (int i = 0; i < 4; ++i) {
                const double phase = std::fmod(visualTime_ * (2.2 + i * 0.17)
                    + engine.localPosition.y * 0.013 + i * 0.23, 1.0);
                const sim::Vec2 particlePosition = nozzleWorld
                    + exhaustDirection * (flameLength * (0.45 + phase * 0.8))
                    + side * (std::sin(phase * 19.0 + i) * flameWidth * 0.65);
                const float radius = std::max(0.65f,
                    static_cast<float>((1.0 - phase) * flameWidth * zoom_ * 0.32));
                sf::CircleShape particle(radius, 12);
                particle.setOrigin(radius, radius);
                particle.setPosition(worldToScreen(particlePosition));
                particle.setFillColor(engine.reversing ? sf::Color(255, 150, 70, 100)
                                                       : sf::Color(85, 190, 255, 110));
                window_.draw(particle, sf::BlendAdd);
            }
        }
    }

    void drawSpacecrafts() {
        for (const auto& ship : simulation_.spacecrafts()) {
            drawEngineEffects(ship);
            const bool cruiser = ship.spacecraftClass == sim::SpacecraftClass::HeavyCruiser;
            drawTextureSprite(cruiser ? cruiserTexture_ : interceptorTexture_,
                              cruiser ? cruiserLoaded_ : interceptorLoaded_,
                              ship.body.position, ship.body.angle, ship.length, ship.width,
                              cruiser ? sf::Color(62, 70, 80) : sf::Color(105, 125, 138),
                              cruiser, ship.alive() ? sf::Color::White
                                                    : sf::Color(72, 66, 62, 175));
            for (const auto& turret : ship.turrets) {
                const sim::Vec2 base = ship.body.position
                    + sim::rotated(turret.localPosition, ship.body.angle);
                const double angle = ship.body.angle + turret.localAngle;
                const sim::Vec2 muzzle = base + sim::rotated({24.0, 0.0}, angle);
                sf::Vertex barrel[]{sf::Vertex(worldToScreen(base), sf::Color(85, 95, 108)),
                                   sf::Vertex(worldToScreen(muzzle), sf::Color(190, 210, 220))};
                window_.draw(barrel, 2, sf::Lines);
                if (turret.muzzleFlashTimer > 0.0) {
                    sf::CircleShape flash(5.0f);
                    flash.setOrigin(5.0f, 5.0f);
                    flash.setPosition(worldToScreen(muzzle));
                    flash.setFillColor(sf::Color(180, 235, 255, 210));
                    window_.draw(flash, sf::BlendAdd);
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
                        sf::Vertex(worldToScreen(start), sf::Color(18, 12, 10, 230)),
                        sf::Vertex(worldToScreen(end), sf::Color(5, 4, 4, 210))
                    };
                    window_.draw(crack, 2, sf::Lines);
                }
            }
            if (ship.id == simulation_.activeSpacecraftId() && ship.alive()) {
                const double halfLength = ship.length * 0.5 + 4.0;
                const double halfWidth = ship.width * 0.5 + 4.0;
                const double arm = std::min(ship.length, ship.width) * 0.16 + 2.0;
                const sf::Color color(85, 230, 255, 175);
                const std::array<sim::Vec2, 4> corners{{
                    {halfLength, halfWidth}, {halfLength, -halfWidth},
                    {-halfLength, halfWidth}, {-halfLength, -halfWidth}
                }};
                for (const auto& corner : corners) {
                    const double signX = corner.x > 0.0 ? -1.0 : 1.0;
                    const double signY = corner.y > 0.0 ? -1.0 : 1.0;
                    const sim::Vec2 worldCorner = ship.body.position
                        + sim::rotated(corner, ship.body.angle);
                    const sim::Vec2 horizontal = ship.body.position
                        + sim::rotated(corner + sim::Vec2{signX * arm, 0.0}, ship.body.angle);
                    const sim::Vec2 vertical = ship.body.position
                        + sim::rotated(corner + sim::Vec2{0.0, signY * arm}, ship.body.angle);
                    const sf::Vertex h[]{sf::Vertex(worldToScreen(worldCorner), color),
                                         sf::Vertex(worldToScreen(horizontal), color)};
                    const sf::Vertex v[]{sf::Vertex(worldToScreen(worldCorner), color),
                                         sf::Vertex(worldToScreen(vertical), color)};
                    window_.draw(h, 2, sf::Lines);
                    window_.draw(v, 2, sf::Lines);
                }
            }
        }
    }

    void drawDockingGuidance() {
        const sim::Spacecraft& ship = simulation_.activeSpacecraft();
        if (!ship.alive() || ship.docked()) return;
        const sim::DockingSolution solution = simulation_.dockingSolution();
        if (!solution.hasPort || solution.distance > 2'000.0
            || solution.portId >= simulation_.station().ports.size()) return;
        const sim::DockingPort& port = simulation_.station().ports[solution.portId];
        const sim::Vec2 portPosition = simulation_.station().worldPoint(port.localPosition);
        const sim::Vec2 normal = simulation_.station().worldDirection(port.outwardNormal);
        const sim::Vec2 side = sim::perpendicular(normal);
        const sim::Vec2 targetCenter = portPosition + normal * (ship.length * 0.5);
        const bool assist = ship.dockingAssistPort.has_value();
        const bool softCaptureAvailable = solution.distance <= 250.0
            && solution.relativeSpeed <= 25.0
            && solution.orientationError <= 75.0 * sim::constants::pi / 180.0;
        const sf::Color color = solution.canDock ? sf::Color(75, 255, 125, 230)
            : assist ? sf::Color(65, 220, 255, 220)
            : softCaptureAvailable ? sf::Color(255, 220, 75, 220)
                                   : sf::Color(255, 130, 70, 185);

        const double corridorLength = std::max(140.0, std::min(420.0, ship.length * 1.7));
        const double nearWidth = std::max(10.0, ship.width * 0.18);
        const double farWidth = std::max(45.0, ship.width * 0.85);
        const std::array<std::pair<sim::Vec2, sim::Vec2>, 4> corridor{{
            {portPosition + side * nearWidth,
             portPosition + normal * corridorLength + side * farWidth},
            {portPosition - side * nearWidth,
             portPosition + normal * corridorLength - side * farWidth},
            {portPosition - side * nearWidth, portPosition + side * nearWidth},
            {ship.sternPoint(), portPosition}
        }};
        for (const auto& segment : corridor) {
            const sf::Vertex line[]{sf::Vertex(worldToScreen(segment.first), color),
                                    sf::Vertex(worldToScreen(segment.second), color)};
            window_.draw(line, 2, sf::Lines);
        }

        const double targetAngle = std::atan2(normal.y, normal.x);
        sf::ConvexShape ghost(5);
        const std::array<sim::Vec2, 5> local{{
            {ship.length * 0.5, 0.0}, {ship.length * 0.12, ship.width * 0.5},
            {-ship.length * 0.5, ship.width * 0.38},
            {-ship.length * 0.5, -ship.width * 0.38},
            {ship.length * 0.12, -ship.width * 0.5}
        }};
        for (std::size_t i = 0; i < local.size(); ++i) {
            ghost.setPoint(i, worldToScreen(targetCenter + sim::rotated(local[i], targetAngle)));
        }
        ghost.setFillColor(sf::Color(color.r, color.g, color.b, 18));
        ghost.setOutlineThickness(1.0f);
        ghost.setOutlineColor(sf::Color(color.r, color.g, color.b, 135));
        window_.draw(ghost);

        const sf::Vector2f labelPosition = worldToScreen(
            portPosition + normal * (corridorLength + 25.0));
        std::string label;
        if (assist) label = "МЯГКИЙ ЗАХВАТ: отпустите управление";
        else if (solution.canDock) label = "F — ЗАЩЁЛКНУТЬ ДОК";
        else if (softCaptureAvailable) label = "F — ВКЛЮЧИТЬ МЯГКИЙ ЗАХВАТ";
        else label = "ВХОД КОРМОЙ В КОРИДОР";
        drawText(label, labelPosition.x, labelPosition.y,
                 static_cast<unsigned>(13 * uiScale()), color);
    }

    void drawLockRange() {
        if (simulation_.selectedWeapon() != sim::WeaponType::HomingMissile) return;
        const float radius = static_cast<float>(sim::constants::targetAcquisitionRange * zoom_);
        if (radius < 6.0f || radius > 10'000.0f) return;
        sf::CircleShape circle(radius, 160);
        circle.setOrigin(radius, radius);
        circle.setPosition(worldToScreen(simulation_.activeSpacecraft().body.position));
        circle.setFillColor(sf::Color::Transparent);
        circle.setOutlineThickness(1.0f);
        circle.setOutlineColor(sf::Color(70, 205, 235, 85));
        window_.draw(circle);
    }

    sf::FloatRect radarBounds() const {
        const float scale = uiScale();
        const float size = 300.0f * scale;
        return {static_cast<float>(window_.getSize().x) - size - 12.0f * scale,
                12.0f * scale, size, size};
    }

    std::optional<sf::Vector2f> radarPosition(const sim::Vec2& world) const {
        constexpr double range = 10'000.0;
        const sim::Vec2 relative = world - simulation_.activeSpacecraft().body.position;
        if (relative.lengthSquared() > range * range) return std::nullopt;
        const sf::FloatRect bounds = radarBounds();
        const sf::Vector2f center(bounds.left + bounds.width * 0.5f,
                                  bounds.top + bounds.height * 0.5f);
        const float scale = bounds.width * 0.46f / static_cast<float>(range);
        return sf::Vector2f(center.x + static_cast<float>(relative.x) * scale,
                            center.y - static_cast<float>(relative.y) * scale);
    }

    bool handleRadarClick(sf::Vector2i mouse) {
        const sf::FloatRect bounds = radarBounds();
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        if (!bounds.contains(point)) return false;
        const sim::Asteroid* nearest = nullptr;
        float nearestDistance = 12.0f * uiScale();
        for (const auto& asteroid : simulation_.asteroids()) {
            const auto contact = radarPosition(asteroid.body.position);
            if (!contact) continue;
            const float dx = contact->x - point.x;
            const float dy = contact->y - point.y;
            const float distance = std::sqrt(dx * dx + dy * dy);
            if (distance < nearestDistance) nearest = &asteroid, nearestDistance = distance;
        }
        if (nearest) {
            const auto result = simulation_.selectTarget(nearest->id);
            showStatus(result.status == sim::TargetSelectionStatus::Acquired
                ? "Цель захвачена с РЛС" : "Контакт вне дальности пуска");
        }
        return true;
    }

    void drawRadarBlip(const sim::Vec2& world, float radius, sf::Color color) {
        const auto position = radarPosition(world);
        if (!position) return;
        sf::CircleShape blip(radius * uiScale(), 16);
        blip.setOrigin(blip.getRadius(), blip.getRadius());
        blip.setPosition(*position);
        blip.setFillColor(color);
        window_.draw(blip, sf::BlendAdd);
    }

    void drawRadar() {
        const sf::FloatRect bounds = radarBounds();
        const sf::Vector2f center(bounds.left + bounds.width * 0.5f,
                                  bounds.top + bounds.height * 0.5f);
        const float radius = bounds.width * 0.47f;
        sf::CircleShape screen(radius, 96);
        screen.setOrigin(radius, radius);
        screen.setPosition(center);
        screen.setFillColor(sf::Color(5, 26, 22, 225));
        screen.setOutlineThickness(2.0f);
        screen.setOutlineColor(sf::Color(70, 190, 130));
        window_.draw(screen);
        for (int i = 1; i <= 4; ++i) {
            sf::CircleShape ring(radius * i / 4.0f, 72);
            ring.setOrigin(ring.getRadius(), ring.getRadius());
            ring.setPosition(center);
            ring.setFillColor(sf::Color::Transparent);
            ring.setOutlineThickness(1.0f);
            ring.setOutlineColor(sf::Color(55, 150, 105, 65));
            window_.draw(ring);
        }
        const double scan = visualTime_ * 1.8;
        for (int i = 14; i >= 0; --i) {
            const double angle = scan - i * 0.04;
            const sf::Vertex ray[]{sf::Vertex(center, sf::Color(60, 255, 155, 12)),
                sf::Vertex({center.x + static_cast<float>(std::cos(angle) * radius),
                            center.y + static_cast<float>(std::sin(angle) * radius)},
                           sf::Color(60, 255, 155, static_cast<sf::Uint8>(35 + (14 - i) * 8)))};
            window_.draw(ray, 2, sf::Lines, sf::BlendAdd);
        }

        drawRadarBlip(simulation_.station().body.position, 5.0f, sf::Color(180, 130, 255));
        for (const auto& port : simulation_.station().ports) {
            if (port.occupiedShip) drawRadarBlip(simulation_.station().worldPoint(port.localPosition),
                                                 2.0f, sf::Color(255, 165, 65));
        }
        for (const auto& ship : simulation_.spacecrafts()) {
            if (ship.id != simulation_.activeSpacecraftId())
                drawRadarBlip(ship.body.position, 3.4f, sf::Color(105, 225, 255));
        }
        for (const auto& asteroid : simulation_.asteroids()) {
            const bool selected = simulation_.selectedTarget() == asteroid.id;
            const sf::Color color = selected ? sf::Color(255, 75, 70)
                : asteroid.motion == sim::AsteroidMotion::Static ? sf::Color(155, 180, 165)
                : asteroid.motion == sim::AsteroidMotion::Inertial ? sf::Color(255, 180, 75)
                : sf::Color(75, 210, 235);
            drawRadarBlip(asteroid.body.position, selected ? 3.7f : 2.1f, color);
        }
        for (const auto& missile : simulation_.missiles())
            drawRadarBlip(missile.body.position, 1.8f, sf::Color(90, 230, 255));
        for (const auto& projectile : simulation_.projectiles())
            drawRadarBlip(projectile.body.position, 1.3f, sf::Color(235, 250, 255));
        sf::ConvexShape own(3);
        own.setPoint(0, {center.x + 7.0f * uiScale(), center.y});
        own.setPoint(1, {center.x - 5.0f * uiScale(), center.y - 5.0f * uiScale()});
        own.setPoint(2, {center.x - 5.0f * uiScale(), center.y + 5.0f * uiScale()});
        own.setFillColor(sf::Color(120, 255, 185));
        window_.draw(own);
        drawText("РЛС 10 км", bounds.left + 9.0f * uiScale(), bounds.top + 7.0f * uiScale(),
                 static_cast<unsigned>(14 * uiScale()), sf::Color(120, 245, 180));
    }

    std::string cameraLabel() const {
        if (camera_.mode == app::CameraMode::FollowShip) return "КОРАБЛЬ";
        if (camera_.mode == app::CameraMode::FollowStation) return "СТАНЦИЯ";
        if (camera_.mode == app::CameraMode::FollowMissile) return "РАКЕТА";
        return "СВОБОДНАЯ";
    }

    void drawHud() {
        const auto& ship = simulation_.activeSpacecraft();
        const float scale = uiScale();
        const float x = 12.0f * scale;
        const float y = 12.0f * scale;
        const float width = 430.0f * scale;
        const float height = 290.0f * scale;
        drawPanel(x, y, width, height, sf::Color(9, 15, 28, 225));
        const auto line = [&](const std::string& text, int index, sf::Color color = sf::Color(210, 220, 235)) {
            drawText(text, x + 12.0f * scale, y + (10.0f + index * 23.0f) * scale,
                     static_cast<unsigned>(15 * scale), color);
        };
        line(std::string(className(ship.spacecraftClass)) + "  [TAB]", 0, sf::Color(105, 215, 255));
        line("HP: " + fixed(ship.hitPoints, 0) + " / " + fixed(ship.maximumHitPoints, 0), 1,
             ship.hitPoints > ship.maximumHitPoints * 0.3 ? sf::Color(130, 235, 145)
                                                          : sf::Color(255, 90, 90));
        line("Масса: " + fixed(ship.totalMass() / 1000.0, 2) + " т", 2);
        line("Топливо: " + fixed(ship.fuelMass / 1000.0, 2) + " / "
             + fixed(ship.maximumFuelMass / 1000.0, 2) + " т", 3);
        line("Скорость: " + fixed(ship.body.velocity.length(), 1) + " м/с", 4);
        line("Боезапас: STD " + std::to_string(ship.standardAmmo)
             + "  HOM " + std::to_string(ship.homingAmmo)
             + (ship.spacecraftClass == sim::SpacecraftClass::HeavyCruiser
                ? "  RG " + std::to_string(ship.railgunAmmo) : ""), 5);
        line(std::string("Оружие [1/2/3]: ") + weaponName(ship.selectedWeapon), 6,
             ship.selectedWeapon == sim::WeaponType::Railgun ? sf::Color(170, 220, 255)
             : ship.selectedWeapon == sim::WeaponType::HomingMissile ? sf::Color(65, 235, 255)
                                                                      : sf::Color(255, 205, 75));
        std::string target = "Цель: нет";
        if (simulation_.selectedTarget()) target = "Цель #" + std::to_string(*simulation_.selectedTarget())
            + "  " + fixed(simulation_.selectedTargetDistance() / 1000.0, 2) + " км  "
            + (simulation_.selectedTargetInRange() ? "LOCKED" : "OUT OF RANGE");
        line(target, 7, simulation_.selectedTargetInRange() ? sf::Color(70, 225, 255)
                                                            : sf::Color(180, 175, 160));
        const sim::DockingSolution docking = simulation_.dockingSolution();
        if (ship.docked()) {
            line("СТЫКОВКА: ЗАФИКСИРОВАН — идёт снабжение", 8, sf::Color(80, 245, 135));
        } else if (docking.hasPort) {
            const bool captureZone = docking.distance <= 250.0
                && docking.relativeSpeed <= 25.0
                && docking.orientationError <= 75.0 * sim::constants::pi / 180.0;
            std::string dockingText = "Док " + std::to_string(docking.portId)
                + ": D " + fixed(docking.distance, 0) + "м  V "
                + fixed(docking.relativeSpeed, 1) + "  A "
                + fixed(docking.orientationError * 180.0 / sim::constants::pi, 1) + "°";
            if (ship.dockingAssistPort) dockingText += "  SOFT CAPTURE";
            else if (captureZone) dockingText += "  [F] ЗАХВАТ";
            line(dockingText, 8, docking.canDock ? sf::Color(80, 245, 135)
                : captureZone ? sf::Color(80, 220, 255) : sf::Color(245, 195, 75));
        } else line("Совместимый свободный док: нет", 8);
        line("Камера: " + cameraLabel() + "  Счёт: " + std::to_string(simulation_.score()), 9);
        line("W/Q/E тяга, S реверс кормовых, Space огонь, F стыковка", 10, sf::Color(155, 175, 200));
        line("Home корабль, O станция, ПКМ/стрелки камера, H помощь", 11,
             sf::Color(155, 175, 200));

        if (diagnostics_) drawDiagnostics();
        if (help_) drawHelp();
        if (paused_) drawCentered("ПАУЗА", sf::Color(255, 220, 90));
        if (!ship.alive()) drawCentered("КОРАБЛЬ УНИЧТОЖЕН — TAB ИЛИ R",
                                        sf::Color(255, 85, 65));
        if (statusTimer_ > 0.0) {
            drawText(status_, x + width + 12.0f * scale, y, static_cast<unsigned>(16 * scale),
                     sf::Color(255, 215, 95));
        }
    }

    void drawDiagnostics() {
        const float scale = uiScale();
        const float width = 430.0f * scale;
        const float x = window_.getSize().x - width - 12.0f * scale;
        const float y = 322.0f * scale;
        drawPanel(x, y, width, 245.0f * scale, sf::Color(8, 14, 27, 230));
        const auto& t = simulation_.telemetry();
        const auto& st = simulation_.stationTelemetry();
        const std::array<std::string, 9> lines{{
            "F1 — ДИАГНОСТИКА",
            "Сила: " + engineering(t.netForce.length(), "N"),
            "Ускорение: " + fixed(t.acceleration.length(), 5) + " м/с²",
            "Момент: " + engineering(t.netTorque, "N·m"),
            "Тяга W/Q/E/S: " + fixed(t.centralThrust / 1000.0, 0) + "/"
                + fixed(t.leftThrust / 1000.0, 0) + "/" + fixed(t.rightThrust / 1000.0, 0)
                + "/" + fixed(t.retroThrust / 1000.0, 0) + " кН",
            "g Сатурн/Пан: " + fixed(t.saturnAcceleration.length(), 7) + " / "
                + fixed(t.panAcceleration.length(), 10) + " м/с²",
            "Щит: " + std::to_string(st.shieldContacts) + " контактов, реакция "
                + engineering(st.shieldReactionForce.length(), "N"),
            "Станционная коррекция: " + engineering(st.stationkeepingForce.length(), "N"),
            "Объекты A/M/P: " + std::to_string(simulation_.asteroids().size()) + "/"
                + std::to_string(simulation_.missiles().size()) + "/"
                + std::to_string(simulation_.projectiles().size()) + "  FPS " + fixed(fps_, 0)
        }};
        for (std::size_t i = 0; i < lines.size(); ++i) {
            drawText(lines[i], x + 12.0f * scale, y + (8.0f + i * 25.0f) * scale,
                     static_cast<unsigned>(14 * scale), i == 0 ? sf::Color(110, 215, 255)
                                                               : sf::Color(205, 215, 230));
        }
    }

    void drawHelp() {
        const float scale = uiScale();
        const float width = 570.0f * scale;
        const float height = 285.0f * scale;
        const float x = (window_.getSize().x - width) * 0.5f;
        const float y = (window_.getSize().y - height) * 0.5f;
        drawPanel(x, y, width, height, sf::Color(6, 12, 24, 245));
        const std::array<std::string, 10> lines{{
            "УПРАВЛЕНИЕ", "W — основные; Q/E — боковые; S — слабый реверс тех же кормовых двигателей",
            "A/D — отклонение центрального сопла перехватчика",
            "1/2/3 — STD/HOMING/RAILGUN; Space — огонь",
            "ЛКМ — цель; цель можно выбрать непосредственно на РЛС",
            "Tab — сменить корабль; войдите кормой в коридор и F — мягкий захват",
            "Home — камера корабля; O — станция; C — свободная камера",
            "ПКМ/стрелки — перемещение; колесо — масштаб; M — панель ракет",
            "P — пауза; R — сброс seed; N — новая сцена; G — гравитация Пана",
            "F1 — телеметрия; H — закрыть помощь"
        }};
        for (std::size_t i = 0; i < lines.size(); ++i) {
            drawText(lines[i], x + 16.0f * scale, y + (10.0f + i * 26.0f) * scale,
                     static_cast<unsigned>((i == 0 ? 19 : 14) * scale),
                     i == 0 ? sf::Color(105, 215, 255) : sf::Color(205, 215, 230));
        }
    }

    void drawCentered(const std::string& text, sf::Color color) {
        if (!fontLoaded_) return;
        sf::Text drawable;
        drawable.setFont(font_);
        drawable.setString(utf8(text));
        drawable.setCharacterSize(static_cast<unsigned>(26 * uiScale()));
        drawable.setFillColor(color);
        const sf::FloatRect bounds = drawable.getLocalBounds();
        const sf::Vector2f center = screenCenter();
        drawable.setPosition(center.x - bounds.width * 0.5f, center.y - 50.0f);
        window_.draw(drawable);
    }

    sf::FloatRect missilePanelBounds() const {
        const float scale = uiScale();
        const float width = 450.0f * scale;
        const float height = (42.0f + 24.0f * simulation_.missiles().size()) * scale;
        const float targetX = window_.getSize().x - width - 12.0f * scale;
        const float x = targetX + static_cast<float>((1.0 - missilePanelOpen_) * (width + 20.0));
        const float y = std::max(320.0f * scale, window_.getSize().y - height - 18.0f * scale);
        return {x, y, width, height};
    }

    bool handleMissilePanelClick(sf::Vector2i mouse) {
        if (missilePanelOpen_ < 0.55 || simulation_.missiles().empty()) return false;
        const sf::FloatRect bounds = missilePanelBounds();
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        if (!bounds.contains(point)) return false;
        const int row = static_cast<int>((point.y - bounds.top - 40.0f * uiScale())
                                         / (24.0f * uiScale()));
        if (row >= 0 && row < static_cast<int>(simulation_.missiles().size())) {
            const auto& missile = simulation_.missiles()[static_cast<std::size_t>(row)];
            camera_.followMissile(missile.id, missile.body.position);
        }
        return true;
    }

    void drawMissilePanel() {
        if (missilePanelOpen_ <= 0.01 || simulation_.missiles().empty()) return;
        const float scale = uiScale();
        const sf::FloatRect bounds = missilePanelBounds();
        drawPanel(bounds.left, bounds.top, bounds.width, bounds.height, sf::Color(8, 15, 28, 235));
        drawText("АКТИВНЫЕ РАКЕТЫ [M]", bounds.left + 10.0f * scale,
                 bounds.top + 8.0f * scale, static_cast<unsigned>(15 * scale),
                 sf::Color(95, 220, 255));
        for (std::size_t i = 0; i < simulation_.missiles().size(); ++i) {
            const auto& missile = simulation_.missiles()[i];
            const float y = bounds.top + (40.0f + i * 24.0f) * scale;
            const double initialFuel = missile.type == sim::MissileType::Homing ? 210.0 : 130.0;
            const std::string state = missile.guidanceState == sim::GuidanceState::Tracking ? "TRACKING"
                : missile.guidanceState == sim::GuidanceState::Lost ? "LOST"
                : missile.actualThrust > 0.0 ? "BOOST" : "BALLISTIC";
            const std::string line = "#" + std::to_string(missile.id)
                + (missile.type == sim::MissileType::Homing ? " HOM" : " STD")
                + " F:" + fixed(100.0 * missile.fuelMass / initialFuel, 0) + "% V:"
                + fixed(missile.body.velocity.length(), 0) + " T:" + fixed(missile.age, 1)
                + " ->" + (missile.target ? std::to_string(*missile.target) : "-") + " " + state;
            drawText(line, bounds.left + 9.0f * scale, y,
                     static_cast<unsigned>(12 * scale), sf::Color(205, 220, 230));
        }
    }

    sf::RenderWindow window_;
    sim::Simulation simulation_;
    app::CameraController camera_;
    sf::Font font_;
    sf::Texture interceptorTexture_;
    sf::Texture cruiserTexture_;
    sf::Texture stationTexture_;
    sf::Texture standardMissileTexture_;
    sf::Texture homingMissileTexture_;
    bool fontLoaded_{false};
    bool interceptorLoaded_{false};
    bool cruiserLoaded_{false};
    bool stationLoaded_{false};
    bool standardMissileLoaded_{false};
    bool homingMissileLoaded_{false};
    bool paused_{false};
    bool diagnostics_{false};
    bool help_{false};
    bool dragging_{false};
    bool missilePanelHidden_{false};
    sf::Vector2i lastMouse_{};
    std::optional<sim::EntityId> lastLaunchedMissile_;
    double zoom_{1.0};
    const double minimumZoom_{2.0e-6};
    const double maximumZoom_{7.0};
    double visualTime_{0.0};
    double fps_{0.0};
    double statusTimer_{0.0};
    double missilePanelOpen_{0.0};
    std::string status_;
    std::vector<Star> stars_;
    std::vector<EffectParticle> particles_;
    std::mt19937 effectRandom_{0x51A7u};
    std::uniform_real_distribution<double> effectUnit_{0.0, 1.0};
    std::uniform_real_distribution<double> effectAngle_{0.0,
        2.0 * sim::constants::pi};
};

int main() {
    try {
        Application application;
        return application.run();
    } catch (const std::exception& error) {
        std::cerr << "Fatal error: " << error.what() << '\n';
        return 1;
    }
}
