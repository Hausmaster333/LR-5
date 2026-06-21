#include "app/CameraController.hpp"
#include "sim/Simulation.hpp"

#include <SFML/Graphics.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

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

using app::CameraController;
using app::CameraMode;

struct EffectParticle {
    sim::Vec2 position{};
    sim::Vec2 velocity{};
    double age{0.0};
    double lifetime{0.5};
    float size{2.0f};
    sf::Color color{sf::Color::White};
};

class Application {
public:
    Application()
        : window_(sf::VideoMode(1280, 720), utf8("Симулятор полёта у колец Сатурна"),
                  sf::Style::Default), simulation_(42) {
        window_.setVerticalSyncEnabled(true);
        loadFont();
        loadShipTexture();
        loadHomingMissileTexture();
        loadStandardMissileTexture();
        createStarField();
    }

    int run() {
        sf::Clock frameClock;
        double accumulator = 0.0;

        while (window_.isOpen()) {
            double frameTime = std::min(0.25, static_cast<double>(frameClock.restart().asSeconds()));
            updateFps(frameTime);
            processEvents();

            if (!paused_) {
                accumulator += frameTime;
                const sim::ControlState controls = readContinuousControls();
                while (accumulator >= sim::constants::fixedTimeStep) {
                    simulation_.step(sim::constants::fixedTimeStep, controls);
                    accumulator -= sim::constants::fixedTimeStep;
                }
            } else {
                accumulator = 0.0;
            }

            updateCamera(frameTime);
            simulation_.maintainAsteroidField(camera_.position, visibleWorldRadius());
            updateEffects(frameTime);
            updateMissilePanel(frameTime);
            statusTimer_ = std::max(0.0, statusTimer_ - frameTime);
            render();
        }
        return 0;
    }

private:
    void loadFont() {
        const std::array<const char*, 4> candidates{
            "assets/DejaVuSans.ttf",
            "C:/Windows/Fonts/segoeui.ttf",
            "C:/Windows/Fonts/arial.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
        };
        for (const char* path : candidates) {
            if (font_.loadFromFile(path)) {
                fontLoaded_ = true;
                return;
            }
        }
        std::cerr << "Warning: no UI font found; HUD text is disabled.\n";
    }

    void loadShipTexture() {
        const std::array<const char*, 3> candidates{
            "assets/ship.png", "../assets/ship.png", "../../assets/ship.png"
        };
        for (const char* path : candidates) {
            if (shipTexture_.loadFromFile(path)) {
                shipTexture_.setSmooth(true);
                shipTextureLoaded_ = true;
                return;
            }
        }
    }

    void loadHomingMissileTexture() {
        const std::array<const char*, 3> candidates{
            "assets/homing_missile.png", "../assets/homing_missile.png",
            "../../assets/homing_missile.png"
        };
        for (const char* path : candidates) {
            if (homingMissileTexture_.loadFromFile(path)) {
                homingMissileTexture_.setSmooth(true);
                homingMissileTextureLoaded_ = true;
                return;
            }
        }
    }

    void loadStandardMissileTexture() {
        const std::array<const char*, 3> candidates{
            "assets/standard_missile.png", "../assets/standard_missile.png",
            "../../assets/standard_missile.png"
        };
        for (const char* path : candidates) {
            if (standardMissileTexture_.loadFromFile(path)) {
                standardMissileTexture_.setSmooth(true);
                standardMissileTextureLoaded_ = true;
                return;
            }
        }
    }

    void createStarField() {
        std::mt19937 random(20260621);
        std::uniform_real_distribution<float> x(0.0f, 1.0f);
        std::uniform_real_distribution<float> y(0.0f, 1.0f);
        std::uniform_real_distribution<float> brightness(0.35f, 1.0f);
        for (int i = 0; i < 240; ++i) {
            const float b = brightness(random);
            stars_.push_back({x(random), y(random), b});
        }
    }

    void updateFps(double frameTime) {
        if (frameTime <= 0.0) return;
        const double current = 1.0 / frameTime;
        fps_ = fps_ <= 0.0 ? current : fps_ * 0.92 + current * 0.08;
    }

    double visibleWorldRadius() const {
        const sf::Vector2u size = window_.getSize();
        const double diagonal = std::sqrt(static_cast<double>(size.x) * size.x
            + static_cast<double>(size.y) * size.y);
        return 0.5 * diagonal / zoom_;
    }

    void followShip() {
        camera_.followShip(simulation_.spacecraft().body.position);
    }

    void updateCamera(double dt) {
        std::optional<sim::Vec2> missilePosition;
        if (camera_.mode == CameraMode::FollowMissile && camera_.followedMissile) {
            if (const sim::Missile* missile = simulation_.findMissile(*camera_.followedMissile)) {
                missilePosition = missile->body.position;
            }
        }
        if (camera_.updateTrackedPosition(simulation_.spacecraft().body.position,
                                          missilePosition)) {
            showStatus("Отслеживаемая ракета завершила полёт");
        }

        if (camera_.mode == CameraMode::Free) {
            sim::Vec2 direction{};
            if (sf::Keyboard::isKeyPressed(sf::Keyboard::Left)) direction.x -= 1.0;
            if (sf::Keyboard::isKeyPressed(sf::Keyboard::Right)) direction.x += 1.0;
            if (sf::Keyboard::isKeyPressed(sf::Keyboard::Up)) direction.y += 1.0;
            if (sf::Keyboard::isKeyPressed(sf::Keyboard::Down)) direction.y -= 1.0;
            if (direction.lengthSquared() > 0.0) {
                camera_.position += direction.normalized() * (650.0 / zoom_ * dt);
            }
        }
    }

    void emitEngineParticle(const sim::Engine& engine, double localGimbal,
                            double dt, double rateMultiplier, double& accumulator) {
        if (engine.actualThrust <= 0.0) return;
        const auto& ship = simulation_.spacecraft();
        const double ratio = engine.actualThrust / engine.maximumThrust;
        accumulator += dt * rateMultiplier * ratio;
        while (accumulator >= 1.0) {
            accumulator -= 1.0;
            const sim::Vec2 nozzle = ship.body.position
                + sim::rotated(engine.localPosition, ship.body.angle);
            const sim::Vec2 backward = sim::rotated({-1.0, 0.0},
                ship.body.angle + localGimbal);
            const sim::Vec2 lateral = sim::perpendicular(backward);
            const double jitter = particleJitter_(effectRandom_);
            EffectParticle particle;
            particle.position = nozzle + lateral * jitter;
            particle.velocity = ship.body.velocity + backward
                * (55.0 + 75.0 * ratio + 30.0 * std::abs(jitter))
                + lateral * (jitter * 18.0);
            particle.lifetime = 0.20 + 0.28 * particleLifetime_(effectRandom_);
            particle.size = static_cast<float>(1.2 + 2.3 * ratio);
            particle.color = ratio > 0.55
                ? sf::Color(150, 225, 255, 220) : sf::Color(255, 150, 75, 210);
            effectParticles_.push_back(particle);
        }
    }

    void updateEffects(double dt) {
        visualTime_ += dt;
        const auto& ship = simulation_.spacecraft();
        emitEngineParticle(ship.centralEngine, ship.centralEngine.gimbalAngle, dt, 42.0,
                           engineEmissionAccumulators_[0]);
        emitEngineParticle(ship.leftEngine, 0.0, dt, 18.0,
                           engineEmissionAccumulators_[1]);
        emitEngineParticle(ship.rightEngine, 0.0, dt, 18.0,
                           engineEmissionAccumulators_[2]);

        if (shipWasAlive_ && !ship.alive()) {
            for (int i = 0; i < 72; ++i) {
                EffectParticle fragment;
                fragment.position = ship.body.position
                    + sim::rotated({particleJitter_(effectRandom_) * 8.0,
                                    particleJitter_(effectRandom_) * 5.0}, ship.body.angle);
                const double angle = particleAngle_(effectRandom_);
                fragment.velocity = ship.body.velocity
                    + sim::Vec2{std::cos(angle), std::sin(angle)}
                    * (35.0 + 95.0 * particleLifetime_(effectRandom_));
                fragment.lifetime = 0.45 + 1.15 * particleLifetime_(effectRandom_);
                fragment.size = static_cast<float>(1.5 + 3.5
                    * particleLifetime_(effectRandom_));
                fragment.color = i % 3 == 0
                    ? sf::Color(185, 220, 255, 225)
                    : sf::Color(255, 105, 35, 235);
                effectParticles_.push_back(fragment);
            }
        }
        shipWasAlive_ = ship.alive();

        const double damageRate = ship.alive() && ship.hitPoints < 35.0 ? 4.0 : 0.0;
        damageEmissionAccumulator_ += dt * damageRate;
        while (damageEmissionAccumulator_ >= 1.0) {
            damageEmissionAccumulator_ -= 1.0;
            EffectParticle spark;
            spark.position = ship.body.position + sim::rotated({particleJitter_(effectRandom_) * 8.0,
                particleJitter_(effectRandom_) * 5.0}, ship.body.angle);
            const double angle = particleAngle_(effectRandom_);
            spark.velocity = ship.body.velocity + sim::Vec2{std::cos(angle), std::sin(angle)}
                * (25.0 + 45.0 * particleLifetime_(effectRandom_));
            spark.lifetime = 0.25 + 0.45 * particleLifetime_(effectRandom_);
            spark.size = 2.0f;
            spark.color = sf::Color(255, 125, 45, 230);
            effectParticles_.push_back(spark);
        }

        for (auto& particle : effectParticles_) {
            particle.age += dt;
            particle.position += particle.velocity * dt;
            particle.velocity *= std::pow(0.35, dt);
        }
        effectParticles_.erase(std::remove_if(effectParticles_.begin(), effectParticles_.end(),
            [](const EffectParticle& particle) { return particle.age >= particle.lifetime; }),
            effectParticles_.end());
    }

    void updateMissilePanel(double dt) {
        const bool shouldOpen = !simulation_.missiles().empty() && !missilePanelHidden_;
        missilePanelOpen_ += (shouldOpen ? 1.0 : -1.0) * dt * 5.0;
        missilePanelOpen_ = sim::clamp(missilePanelOpen_, 0.0, 1.0);
    }

    sim::ControlState readContinuousControls() const {
        sim::ControlState controls;
        if (!simulation_.spacecraft().alive()) return controls;
        controls.centralEngine = sf::Keyboard::isKeyPressed(sf::Keyboard::W);
        controls.leftEngine = sf::Keyboard::isKeyPressed(sf::Keyboard::Q);
        controls.rightEngine = sf::Keyboard::isKeyPressed(sf::Keyboard::E);
        controls.gimbalLeft = sf::Keyboard::isKeyPressed(sf::Keyboard::A);
        controls.gimbalRight = sf::Keyboard::isKeyPressed(sf::Keyboard::D);
        return controls;
    }

    void processEvents() {
        sf::Event event{};
        while (window_.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window_.close();
            if (event.type == sf::Event::Resized) {
                const sf::FloatRect viewport(0.0f, 0.0f,
                    static_cast<float>(event.size.width), static_cast<float>(event.size.height));
                window_.setView(sf::View(viewport));
            }
            if (event.type == sf::Event::KeyPressed) handleKey(event.key.code);
            if (event.type == sf::Event::MouseWheelScrolled) {
                const double factor = std::pow(1.70, event.mouseWheelScroll.delta);
                zoom_ = sim::clamp(zoom_ * factor, minimumZoom_, maximumZoom_);
            }
            if (event.type == sf::Event::MouseButtonPressed
                && event.mouseButton.button == sf::Mouse::Left) {
                const sf::Vector2i mouse{event.mouseButton.x, event.mouseButton.y};
                if (!handleMissilePanelClick(mouse) && !handleRadarClick(mouse)) {
                    const sim::Vec2 world = screenToWorld(mouse);
                    const double pickRadius = std::max(5.0, 18.0 / zoom_);
                    const sim::TargetSelectionResult result = simulation_.selectTarget(world, pickRadius);
                    if (result.status == sim::TargetSelectionStatus::OutOfRange) {
                        showStatus("Цель вне дальности: " + fixed(result.distance / 1000.0, 2) + " км");
                    }
                }
            }
            if (event.type == sf::Event::MouseButtonPressed
                && event.mouseButton.button == sf::Mouse::Right) {
                rightMouseDragging_ = true;
                lastDragMouse_ = {event.mouseButton.x, event.mouseButton.y};
                camera_.enterFreeMode();
            }
            if (event.type == sf::Event::MouseButtonReleased
                && event.mouseButton.button == sf::Mouse::Right) {
                rightMouseDragging_ = false;
            }
            if (event.type == sf::Event::MouseMoved && rightMouseDragging_) {
                const sf::Vector2i current{event.mouseMove.x, event.mouseMove.y};
                const sf::Vector2i delta = current - lastDragMouse_;
                camera_.position.x -= static_cast<double>(delta.x) / zoom_;
                camera_.position.y += static_cast<double>(delta.y) / zoom_;
                lastDragMouse_ = current;
            }
        }
    }

    void handleKey(sf::Keyboard::Key key) {
        if (key == sf::Keyboard::Escape) window_.close();
        if (key == sf::Keyboard::Num1) simulation_.setSelectedWeapon(sim::MissileType::Standard);
        if (key == sf::Keyboard::Num2) simulation_.setSelectedWeapon(sim::MissileType::Homing);
        if (key == sf::Keyboard::Space && !paused_) {
            const sim::FireResult result = simulation_.tryFire(simulation_.selectedWeapon());
            if (!result.success) showStatus(result.error);
            else {
                missilePanelHidden_ = false;
                if (result.missileId) lastLaunchedMissile_ = result.missileId;
            }
        }
        if (key == sf::Keyboard::P) paused_ = !paused_;
        if (key == sf::Keyboard::F1) diagnosticsVisible_ = !diagnosticsVisible_;
        if (key == sf::Keyboard::H) helpVisible_ = !helpVisible_;
        if (key == sf::Keyboard::M) missilePanelHidden_ = !missilePanelHidden_;
        if (key == sf::Keyboard::Home) followShip();
        if (key == sf::Keyboard::C) {
            if (camera_.mode == CameraMode::FollowShip) {
                camera_.enterFreeMode();
                camera_.position = simulation_.spacecraft().body.position;
            } else followShip();
        }
        if (key == sf::Keyboard::G) {
            simulation_.togglePanGravity();
            showStatus(simulation_.panGravityEnabled()
                ? "Гравитация Пана включена" : "Гравитация Пана отключена");
        }
        if (key == sf::Keyboard::R) {
            simulation_.reset(simulation_.seed());
            followShip();
            effectParticles_.clear();
            shipWasAlive_ = true;
            damageEmissionAccumulator_ = 0.0;
            showStatus("Сцена восстановлена");
        }
        if (key == sf::Keyboard::N) {
            const std::uint32_t newSeed = std::random_device{}();
            simulation_.reset(newSeed);
            followShip();
            effectParticles_.clear();
            shipWasAlive_ = true;
            damageEmissionAccumulator_ = 0.0;
            showStatus("Создана новая сцена, seed " + std::to_string(newSeed));
        }
    }

    void showStatus(const std::string& message) {
        statusMessage_ = message;
        statusTimer_ = 2.5;
    }

    sf::Vector2f screenCenter() const {
        const sf::Vector2u size = window_.getSize();
        return {static_cast<float>(size.x) * 0.5f, static_cast<float>(size.y) * 0.5f};
    }

    sf::Vector2f worldToScreen(const sim::Vec2& world) const {
        const sf::Vector2f center = screenCenter();
        return {
            center.x + static_cast<float>((world.x - camera_.position.x) * zoom_),
            center.y - static_cast<float>((world.y - camera_.position.y) * zoom_)
        };
    }

    sim::Vec2 screenToWorld(const sf::Vector2i& screen) const {
        const sf::Vector2f center = screenCenter();
        return {
            camera_.position.x + (static_cast<double>(screen.x) - center.x) / zoom_,
            camera_.position.y - (static_cast<double>(screen.y) - center.y) / zoom_
        };
    }

    void render() {
        window_.clear(sf::Color(5, 8, 18));
        drawStars();
        drawSaturnRings();
        drawGravitySources();
        drawLockRange();
        drawAsteroids();
        drawEffectParticles();
        drawMissiles();
        drawSpacecraft();
        if (diagnosticsVisible_) drawForceVectors();
        drawRadar();
        drawHud();
        drawMissilePanel();
        window_.display();
    }

    void drawLockRange() {
        if (simulation_.selectedWeapon() != sim::MissileType::Homing
            && !diagnosticsVisible_) return;
        const float radius = static_cast<float>(sim::constants::targetAcquisitionRange * zoom_);
        const sf::Vector2u size = window_.getSize();
        const float diagonal = std::sqrt(static_cast<float>(size.x * size.x + size.y * size.y));
        if (radius < 5.0f || radius > diagonal * 1.5f) return;
        sf::CircleShape circle(radius, 160);
        circle.setOrigin(radius, radius);
        circle.setPosition(worldToScreen(simulation_.spacecraft().body.position));
        circle.setFillColor(sf::Color::Transparent);
        circle.setOutlineThickness(1.0f);
        circle.setOutlineColor(sf::Color(70, 205, 235, 95));
        window_.draw(circle);
    }

    void drawEffectParticles() {
        for (const auto& particle : effectParticles_) {
            const double remaining = 1.0 - particle.age / particle.lifetime;
            sf::CircleShape shape(std::max(0.7f, particle.size
                * static_cast<float>(zoom_)));
            const float radius = shape.getRadius();
            shape.setOrigin(radius, radius);
            shape.setPosition(worldToScreen(particle.position));
            sf::Color color = particle.color;
            color.a = static_cast<sf::Uint8>(color.a * sim::clamp(remaining, 0.0, 1.0));
            shape.setFillColor(color);
            window_.draw(shape, sf::BlendAdd);
        }
    }

    void drawStars() {
        const sf::Vector2u size = window_.getSize();
        for (const auto& star : stars_) {
            sf::CircleShape point(star.brightness > 0.8f ? 1.2f : 0.7f);
            point.setPosition(star.x * size.x, star.y * size.y);
            const sf::Uint8 value = static_cast<sf::Uint8>(120 + 135 * star.brightness);
            point.setFillColor(sf::Color(value, value, static_cast<sf::Uint8>(std::min(255, value + 15))));
            window_.draw(point);
        }
    }

    bool circleCanTouchScreen(const sf::Vector2f& center, float radius) const {
        const sf::Vector2f screen = screenCenter();
        const float dx = center.x - screen.x;
        const float dy = center.y - screen.y;
        const sf::Vector2u size = window_.getSize();
        const float halfDiagonal = 0.5f * std::sqrt(static_cast<float>(size.x * size.x + size.y * size.y));
        return std::sqrt(dx * dx + dy * dy) <= radius + halfDiagonal;
    }

    void drawSaturnRings() {
        if (simulation_.gravitySources().empty()) return;
        const sf::Vector2f center = worldToScreen(simulation_.gravitySources()[0].position);
        const float inner = static_cast<float>(sim::constants::aRingInnerRadius * zoom_);
        const float outer = static_cast<float>(sim::constants::aRingOuterRadius * zoom_);
        const float middle = 0.5f * (inner + outer);
        if (middle < 8.0f || middle > 12'000.0f || !circleCanTouchScreen(center, outer)) return;

        sf::CircleShape ring(middle, 256);
        ring.setOrigin(middle, middle);
        ring.setPosition(center);
        ring.setFillColor(sf::Color::Transparent);
        ring.setOutlineColor(sf::Color(151, 139, 112, 115));
        ring.setOutlineThickness(std::max(1.0f, 0.5f * (outer - inner)));
        window_.draw(ring);

        const float panOrbit = static_cast<float>(sim::constants::panOrbitalRadius * zoom_);
        sf::CircleShape orbit(panOrbit, 256);
        orbit.setOrigin(panOrbit, panOrbit);
        orbit.setPosition(center);
        orbit.setFillColor(sf::Color::Transparent);
        orbit.setOutlineColor(sf::Color(80, 110, 140, 110));
        orbit.setOutlineThickness(1.0f);
        window_.draw(orbit);

        constexpr double enckeGapCenter = 133.589e6;
        constexpr double enckeGapWidth = 325e3;
        const float gapRadius = static_cast<float>(enckeGapCenter * zoom_);
        sf::CircleShape gap(gapRadius, 256);
        gap.setOrigin(gapRadius, gapRadius);
        gap.setPosition(center);
        gap.setFillColor(sf::Color::Transparent);
        gap.setOutlineColor(sf::Color(8, 12, 22, 220));
        gap.setOutlineThickness(std::max(1.0f, static_cast<float>(enckeGapWidth * zoom_ * 0.5)));
        window_.draw(gap);
    }

    void drawGravitySources() {
        for (std::size_t i = 0; i < simulation_.gravitySources().size(); ++i) {
            const auto& source = simulation_.gravitySources()[i];
            const sf::Vector2f center = worldToScreen(source.position);
            const float physicalRadius = static_cast<float>(source.radius * zoom_);
            if (!circleCanTouchScreen(center, std::max(physicalRadius, 5.0f))) continue;
            const float radius = std::max(physicalRadius, 4.0f);
            if (radius > 2'000'000.0f) continue;

            sf::CircleShape body(radius, radius > 80.0f ? 128 : 48);
            body.setOrigin(radius, radius);
            body.setPosition(center);
            body.setFillColor(i == 0 ? sf::Color(206, 178, 126) : sf::Color(180, 157, 119));
            body.setOutlineThickness(std::max(1.0f, radius * 0.015f));
            body.setOutlineColor(i == 0 ? sf::Color(242, 221, 176) : sf::Color(220, 205, 174));
            window_.draw(body);

            if (fontLoaded_ && radius >= 5.0f) {
                drawText(source.name + (source.enabled ? "" : " [G off]"),
                         center.x + radius + 6.0f, center.y - 8.0f, 14,
                         sf::Color(220, 220, 225));
            }
        }
    }

    std::vector<sf::Vector2f> asteroidPoints(const sim::Asteroid& asteroid) const {
        std::vector<sf::Vector2f> points;
        std::uint32_t state = asteroid.geometrySeed;
        constexpr int count = 11;
        for (int i = 0; i < count; ++i) {
            state = state * 1664525u + 1013904223u;
            const double factor = 0.76 + 0.24 * ((state >> 8) & 0xffff) / 65535.0;
            const double angle = 2.0 * sim::constants::pi * i / count;
            const sim::Vec2 local{std::cos(angle) * asteroid.radius * factor,
                                  std::sin(angle) * asteroid.radius * factor};
            points.push_back(worldToScreen(asteroid.body.position
                + sim::rotated(local, asteroid.body.angle)));
        }
        return points;
    }

    void drawAsteroids() {
        for (const auto& asteroid : simulation_.asteroids()) {
            const sf::Vector2f center = worldToScreen(asteroid.body.position);
            const float pixelRadius = static_cast<float>(asteroid.radius * zoom_);
            const sf::Vector2u size = window_.getSize();
            if (center.x < -pixelRadius || center.x > size.x + pixelRadius
                || center.y < -pixelRadius || center.y > size.y + pixelRadius) continue;

            sf::Color color;
            if (asteroid.motion == sim::AsteroidMotion::Static) color = sf::Color(125, 126, 135);
            else if (asteroid.motion == sim::AsteroidMotion::Inertial) color = sf::Color(150, 119, 88);
            else color = sf::Color(104, 139, 159);

            if (pixelRadius < 3.0f) {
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
                shape.setOutlineThickness(1.2f);
                shape.setOutlineColor(sf::Color(205, 205, 210));
                window_.draw(shape);
            }

            if (simulation_.selectedTarget() == asteroid.id) {
                const sf::Color markerColor = simulation_.selectedTargetInRange()
                    ? sf::Color(70, 225, 255) : sf::Color(255, 155, 55);
                drawTargetMarker(center, std::max(12.0f, pixelRadius + 6.0f), markerColor);
            }
        }
    }

    void drawTargetMarker(const sf::Vector2f& center, float radius, sf::Color color) {
        const float arm = 8.0f;
        sf::VertexArray lines(sf::Lines, 16);
        const std::array<sf::Vector2f, 8> starts{{
            {center.x - radius, center.y - radius}, {center.x - radius, center.y - radius},
            {center.x + radius, center.y - radius}, {center.x + radius, center.y - radius},
            {center.x - radius, center.y + radius}, {center.x - radius, center.y + radius},
            {center.x + radius, center.y + radius}, {center.x + radius, center.y + radius}
        }};
        const std::array<sf::Vector2f, 8> ends{{
            {center.x - radius + arm, center.y - radius}, {center.x - radius, center.y - radius + arm},
            {center.x + radius - arm, center.y - radius}, {center.x + radius, center.y - radius + arm},
            {center.x - radius + arm, center.y + radius}, {center.x - radius, center.y + radius - arm},
            {center.x + radius - arm, center.y + radius}, {center.x + radius, center.y + radius - arm}
        }};
        for (std::size_t i = 0; i < starts.size(); ++i) {
            lines[i * 2] = sf::Vertex(starts[i], color);
            lines[i * 2 + 1] = sf::Vertex(ends[i], color);
        }
        window_.draw(lines);
    }

    void drawMissiles() {
        for (const auto& missile : simulation_.missiles()) {
            const sf::Vector2f center = worldToScreen(missile.body.position);
            const double physicalLength = missile.type == sim::MissileType::Homing ? 10.0 : 8.0;
            const double physicalWidth = missile.type == sim::MissileType::Homing ? 3.0 : 2.5;
            const float bodyLength = std::max(9.0f,
                static_cast<float>(physicalLength * zoom_));
            const float bodyWidth = std::max(3.0f,
                static_cast<float>(physicalWidth * zoom_));
            const float halfLength = bodyLength * 0.5f;
            const sf::Vector2f direction(static_cast<float>(std::cos(missile.body.angle)),
                                         static_cast<float>(-std::sin(missile.body.angle)));
            const sf::Vector2f normal(-direction.y, direction.x);

            if (missile.actualThrust > 0.0) {
                const float thrustRatio = static_cast<float>(missile.actualThrust
                    / missile.maximumThrust);
                const float pulse = 0.88f + 0.12f * static_cast<float>(std::sin(
                    visualTime_ * 37.0 + static_cast<double>(missile.id) * 0.71));
                const float flameLength = (6.0f + 10.0f * thrustRatio) * pulse;
                const float flameWidth = bodyWidth * (0.34f + 0.16f * thrustRatio);
                const sf::Vector2f nozzle = center - direction * halfLength;

                sf::ConvexShape outer(3);
                outer.setPoint(0, nozzle + normal * flameWidth);
                outer.setPoint(1, nozzle - direction * flameLength);
                outer.setPoint(2, nozzle - normal * flameWidth);
                outer.setFillColor(sf::Color(40, 135, 255, 145));
                window_.draw(outer, sf::BlendAdd);

                sf::ConvexShape core(3);
                core.setPoint(0, nozzle + normal * (flameWidth * 0.42f));
                core.setPoint(1, nozzle - direction * (flameLength * 0.72f));
                core.setPoint(2, nozzle - normal * (flameWidth * 0.42f));
                core.setFillColor(sf::Color(215, 248, 255, 235));
                window_.draw(core, sf::BlendAdd);

                for (int i = 0; i < 3; ++i) {
                    const double rawPhase = visualTime_ * (2.5 + i * 0.31)
                        + static_cast<double>(missile.id) * 0.17 + i * 0.29;
                    const float phase = static_cast<float>(rawPhase - std::floor(rawPhase));
                    const float radius = 1.6f * (1.0f - phase) + 0.35f;
                    sf::CircleShape particle(radius);
                    particle.setOrigin(radius, radius);
                    particle.setPosition(nozzle - direction * (flameLength * (0.35f + phase))
                        + normal * static_cast<float>(std::sin(rawPhase * 13.0)) * flameWidth);
                    particle.setFillColor(sf::Color(90, 195, 255,
                        static_cast<sf::Uint8>(180.0f * (1.0f - phase))));
                    window_.draw(particle, sf::BlendAdd);
                }
            }

            const sf::Texture* missileTexture = nullptr;
            if (missile.type == sim::MissileType::Homing && homingMissileTextureLoaded_) {
                missileTexture = &homingMissileTexture_;
            } else if (missile.type == sim::MissileType::Standard
                       && standardMissileTextureLoaded_) {
                missileTexture = &standardMissileTexture_;
            }
            if (missileTexture) {
                sf::Sprite sprite(*missileTexture);
                const sf::Vector2u textureSize = missileTexture->getSize();
                sprite.setOrigin(textureSize.x * 0.5f, textureSize.y * 0.5f);
                sprite.setPosition(center);
                sprite.setScale(bodyLength / static_cast<float>(textureSize.x),
                                bodyWidth / static_cast<float>(textureSize.y));
                sprite.setRotation(static_cast<float>(-missile.body.angle * 180.0
                    / sim::constants::pi));
                window_.draw(sprite);
            } else {
                sf::ConvexShape shape(5);
                shape.setPoint(0, center + direction * halfLength);
                shape.setPoint(1, center + direction * (bodyLength * 0.08f)
                    + normal * (bodyWidth * 0.5f));
                shape.setPoint(2, center - direction * halfLength
                    + normal * (bodyWidth * 0.38f));
                shape.setPoint(3, center - direction * halfLength
                    - normal * (bodyWidth * 0.38f));
                shape.setPoint(4, center + direction * (bodyLength * 0.08f)
                    - normal * (bodyWidth * 0.5f));
                shape.setFillColor(missile.type == sim::MissileType::Homing
                    ? sf::Color(75, 190, 210) : sf::Color(225, 170, 55));
                shape.setOutlineThickness(0.8f);
                shape.setOutlineColor(sf::Color(220, 235, 240));
                window_.draw(shape);
            }

            if (camera_.mode == CameraMode::FollowMissile
                && camera_.followedMissile == missile.id) {
                const float markerRadius = std::max(9.0f, bodyLength * 0.75f);
                sf::CircleShape tracked(markerRadius, 32);
                tracked.setOrigin(markerRadius, markerRadius);
                tracked.setPosition(center);
                tracked.setFillColor(sf::Color::Transparent);
                tracked.setOutlineThickness(1.0f);
                tracked.setOutlineColor(sf::Color(85, 235, 255, 180));
                window_.draw(tracked);
            }
        }
    }

    void drawWorldPolygon(const std::vector<sim::Vec2>& localPoints, const sim::Vec2& position,
                          double angle, sf::Color fill, sf::Color outline = sf::Color::Transparent,
                          sf::BlendMode blend = sf::BlendAlpha) {
        sf::ConvexShape shape(localPoints.size());
        for (std::size_t i = 0; i < localPoints.size(); ++i) {
            shape.setPoint(i, worldToScreen(position + sim::rotated(localPoints[i], angle)));
        }
        shape.setFillColor(fill);
        shape.setOutlineColor(outline);
        shape.setOutlineThickness(outline == sf::Color::Transparent ? 0.0f : 1.2f);
        window_.draw(shape, blend);
    }

    void drawSpacecraft() {
        const auto& ship = simulation_.spacecraft();
        auto drawFlame = [&](const sim::Engine& engine, double gimbal) {
            if (engine.actualThrust <= 0.0) return;
            const double ratio = engine.actualThrust / engine.maximumThrust;
            const sim::Vec2 nozzle = engine.localPosition;
            const sim::Vec2 back = sim::rotated({-1.0, 0.0}, gimbal);
            const sim::Vec2 side = sim::perpendicular(back).normalized();
            const double pulse = 0.90 + 0.10 * std::sin(visualTime_ * 31.0
                + engine.localPosition.y * 0.7);
            const double length = (4.0 + 11.0 * ratio) * pulse;
            const std::vector<sim::Vec2> outer{
                nozzle + side * 1.5,
                nozzle + back * length,
                nozzle - side * 1.5
            };
            const std::vector<sim::Vec2> core{
                nozzle + side * 0.65,
                nozzle + back * (length * 0.72),
                nozzle - side * 0.65
            };
            drawWorldPolygon(outer, ship.body.position, ship.body.angle,
                             sf::Color(45, 145, 255, 135), sf::Color::Transparent, sf::BlendAdd);
            drawWorldPolygon(core, ship.body.position, ship.body.angle,
                             sf::Color(205, 245, 255, 225), sf::Color::Transparent, sf::BlendAdd);
        };

        drawFlame(ship.centralEngine, ship.centralEngine.gimbalAngle);
        drawFlame(ship.leftEngine, 0.0);
        drawFlame(ship.rightEngine, 0.0);

        const bool usesDetailedSprite = shipTextureLoaded_ && zoom_ * 30.0 >= 8.0;
        if (usesDetailedSprite) {
            sf::Sprite sprite(shipTexture_);
            const sf::Vector2u textureSize = shipTexture_.getSize();
            sprite.setOrigin(textureSize.x * 0.5f, textureSize.y * 0.5f);
            sprite.setPosition(worldToScreen(ship.body.position));
            sprite.setScale(static_cast<float>(30.0 * zoom_ / textureSize.x),
                            static_cast<float>(18.0 * zoom_ / textureSize.y));
            sprite.setRotation(static_cast<float>(-ship.body.angle * 180.0 / sim::constants::pi));
            if (!ship.alive()) sprite.setColor(sf::Color(125, 125, 125, 220));
            window_.draw(sprite);
        } else {
            const std::vector<sim::Vec2> hull{
                {15.0, 0.0}, {8.0, 5.5}, {3.0, 8.0}, {-10.0, 9.0},
                {-14.0, 5.0}, {-11.0, 0.0}, {-14.0, -5.0}, {-10.0, -9.0},
                {3.0, -8.0}, {8.0, -5.5}
            };
            drawWorldPolygon(hull, ship.body.position, ship.body.angle,
                             ship.alive() ? sf::Color(55, 92, 125) : sf::Color(75, 75, 82),
                             sf::Color(180, 220, 240));
            const std::vector<sim::Vec2> centerPanel{{10.0, 0.0}, {2.0, 3.0},
                                                      {-8.0, 2.4}, {-8.0, -2.4}, {2.0, -3.0}};
            drawWorldPolygon(centerPanel, ship.body.position, ship.body.angle,
                             sf::Color(115, 135, 148), sf::Color(160, 205, 225));
        }

        auto drawNozzle = [&](const sim::Engine& engine, double gimbal, double width) {
            const sim::Vec2 back = sim::rotated({-1.0, 0.0}, gimbal);
            const sim::Vec2 side = sim::perpendicular(back);
            const std::vector<sim::Vec2> nozzle{
                engine.localPosition + side * width,
                engine.localPosition + back * 4.2 + side * (width * 0.72),
                engine.localPosition + back * 4.2 - side * (width * 0.72),
                engine.localPosition - side * width
            };
            drawWorldPolygon(nozzle, ship.body.position, ship.body.angle,
                             sf::Color(70, 78, 88), sf::Color(185, 205, 215));
        };
        drawNozzle(ship.centralEngine, ship.centralEngine.gimbalAngle, 1.8);
        drawNozzle(ship.leftEngine, 0.0, 1.25);
        drawNozzle(ship.rightEngine, 0.0, 1.25);

        const double hatchOpen = sim::clamp(ship.hatchTimer / 0.35, 0.0, 1.0);
        if (!usesDetailedSprite || hatchOpen > 0.01) {
            const sf::Vector2f center = worldToScreen(ship.body.position);
            const float hatchRadius = std::max(1.5f, static_cast<float>(1.45 * zoom_));
            sf::CircleShape hatch(hatchRadius, 40);
            hatch.setOrigin(hatchRadius, hatchRadius);
            hatch.setPosition(center);
            hatch.setFillColor(sf::Color(7, 13, 19, hatchOpen > 0.01 ? 235 : 170));
            hatch.setOutlineThickness(usesDetailedSprite ? 0.8f : 1.0f);
            hatch.setOutlineColor(hatchOpen > 0.01
                ? sf::Color(105, 205, 225, 220) : sf::Color(115, 145, 158, 190));
            window_.draw(hatch);
        }
        if (hatchOpen > 0.01) {
            const double offset = 0.18 + hatchOpen * 1.05;
            const std::vector<sim::Vec2> upperDoor{{-1.45, offset}, {1.45, offset},
                                                   {1.45, offset + 0.72}, {-1.45, offset + 0.72}};
            const std::vector<sim::Vec2> lowerDoor{{-1.45, -offset}, {1.45, -offset},
                                                   {1.45, -offset - 0.72}, {-1.45, -offset - 0.72}};
            const sf::Color doorColor(112, 132, 140, 235);
            drawWorldPolygon(upperDoor, ship.body.position, ship.body.angle, doorColor,
                             sf::Color(190, 215, 220, 220));
            drawWorldPolygon(lowerDoor, ship.body.position, ship.body.angle, doorColor,
                             sf::Color(190, 215, 220, 220));
        }
    }

    void drawArrow(const sf::Vector2f& start, const sim::Vec2& vector,
                   double scale, sf::Color color) {
        const sf::Vector2f end(start.x + static_cast<float>(vector.x * scale),
                               start.y - static_cast<float>(vector.y * scale));
        const sf::Vertex line[] = {sf::Vertex(start, color), sf::Vertex(end, color)};
        window_.draw(line, 2, sf::Lines);
        const sf::Vector2f delta = end - start;
        const float length = std::sqrt(delta.x * delta.x + delta.y * delta.y);
        if (length < 2.0f) return;
        const sf::Vector2f direction(delta.x / length, delta.y / length);
        const sf::Vector2f normal(-direction.y, direction.x);
        sf::ConvexShape head(3);
        head.setPoint(0, end);
        head.setPoint(1, end - direction * 8.0f + normal * 4.0f);
        head.setPoint(2, end - direction * 8.0f - normal * 4.0f);
        head.setFillColor(color);
        window_.draw(head);
    }

    void drawForceVectors() {
        const sf::Vector2f start = worldToScreen(simulation_.spacecraft().body.position);
        drawArrow(start, simulation_.telemetry().acceleration, 25.0, sf::Color(90, 255, 120));
        drawArrow(start, simulation_.telemetry().saturnAcceleration, 35.0, sf::Color(255, 210, 80));
        const sim::Vec2 pan = simulation_.telemetry().panAcceleration;
        if (pan.length() > 0.0) drawArrow(start, pan.normalized(), 55.0, sf::Color(90, 210, 255));
    }

    void drawPanel(float x, float y, float width, float height, sf::Color color) {
        sf::RectangleShape panel({width, height});
        panel.setPosition(x, y);
        panel.setFillColor(color);
        panel.setOutlineThickness(1.0f);
        panel.setOutlineColor(sf::Color(80, 95, 120, 180));
        window_.draw(panel);
    }

    void drawText(const std::string& value, float x, float y, unsigned size,
                  sf::Color color = sf::Color::White) {
        if (!fontLoaded_) return;
        sf::Text text;
        text.setFont(font_);
        text.setString(utf8(value));
        text.setCharacterSize(size);
        text.setFillColor(color);
        text.setPosition(x, y);
        window_.draw(text);
    }

    sf::FloatRect radarBounds() const {
        constexpr float diameter = 300.0f;
        constexpr float margin = 12.0f;
        const sf::Vector2u size = window_.getSize();
        return {std::max(margin, static_cast<float>(size.x) - diameter - margin),
                margin, diameter, diameter};
    }

    std::optional<sf::Vector2f> radarContactPosition(const sim::Vec2& worldPosition) const {
        constexpr double radarRange = 10'000.0;
        const sf::FloatRect bounds = radarBounds();
        const sf::Vector2f center(bounds.left + bounds.width * 0.5f,
                                  bounds.top + bounds.height * 0.5f);
        const float radius = bounds.width * 0.5f - 7.0f;
        const auto& ship = simulation_.spacecraft();
        const sim::Vec2 relative = worldPosition - ship.body.position;
        if (relative.lengthSquared() > radarRange * radarRange) return std::nullopt;
        const sim::Vec2 local = sim::rotated(relative, -ship.body.angle);
        const float scale = radius / static_cast<float>(radarRange);
        return sf::Vector2f(center.x - static_cast<float>(local.y) * scale,
                            center.y - static_cast<float>(local.x) * scale);
    }

    bool handleRadarClick(const sf::Vector2i& mouse) {
        const sf::FloatRect bounds = radarBounds();
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        if (!bounds.contains(point)) return false;

        const sf::Vector2f center(bounds.left + bounds.width * 0.5f,
                                  bounds.top + bounds.height * 0.5f);
        const float scopeRadius = bounds.width * 0.5f - 7.0f;
        const sf::Vector2f fromCenter = point - center;
        if (fromCenter.x * fromCenter.x + fromCenter.y * fromCenter.y
            > scopeRadius * scopeRadius) {
            return true;
        }

        const sim::Asteroid* nearest = nullptr;
        float nearestDistanceSquared = 11.0f * 11.0f;
        for (const auto& asteroid : simulation_.asteroids()) {
            const auto contact = radarContactPosition(asteroid.body.position);
            if (!contact) continue;
            const sf::Vector2f difference = *contact - point;
            const float distanceSquared = difference.x * difference.x
                + difference.y * difference.y;
            if (distanceSquared <= nearestDistanceSquared) {
                nearestDistanceSquared = distanceSquared;
                nearest = &asteroid;
            }
        }

        if (!nearest) {
            simulation_.clearTarget();
            showStatus("Захват снят с РЛС");
            return true;
        }

        const sim::TargetSelectionResult result = simulation_.selectTarget(nearest->id);
        if (result.status == sim::TargetSelectionStatus::Acquired) {
            showStatus("Цель #" + std::to_string(nearest->id) + " захвачена с РЛС");
        } else if (result.status == sim::TargetSelectionStatus::OutOfRange) {
            showStatus("Контакт #" + std::to_string(nearest->id) + " вне дальности: "
                + fixed(result.distance / 1000.0, 2) + " км");
        }
        return true;
    }

    void drawRadar() {
        constexpr double scanPeriod = 3.6;
        const sf::FloatRect bounds = radarBounds();
        const sf::Vector2f center(bounds.left + bounds.width * 0.5f,
                                  bounds.top + bounds.height * 0.5f);
        const float radius = bounds.width * 0.5f - 7.0f;

        sf::CircleShape scope(radius, 128);
        scope.setOrigin(radius, radius);
        scope.setPosition(center);
        scope.setFillColor(sf::Color(3, 18, 17, 224));
        scope.setOutlineThickness(2.0f);
        scope.setOutlineColor(sf::Color(70, 225, 150, 205));
        window_.draw(scope);

        for (int i = 1; i <= 3; ++i) {
            const float ringRadius = radius * static_cast<float>(i) / 3.0f;
            sf::CircleShape ring(ringRadius, 96);
            ring.setOrigin(ringRadius, ringRadius);
            ring.setPosition(center);
            ring.setFillColor(sf::Color::Transparent);
            ring.setOutlineThickness(1.0f);
            ring.setOutlineColor(sf::Color(65, 165, 115, i == 3 ? 120 : 75));
            window_.draw(ring);
        }

        sf::VertexArray grid(sf::Lines, 4);
        grid[0] = sf::Vertex({center.x - radius, center.y}, sf::Color(65, 155, 110, 65));
        grid[1] = sf::Vertex({center.x + radius, center.y}, sf::Color(65, 155, 110, 65));
        grid[2] = sf::Vertex({center.x, center.y - radius}, sf::Color(65, 155, 110, 65));
        grid[3] = sf::Vertex({center.x, center.y + radius}, sf::Color(65, 155, 110, 65));
        window_.draw(grid);

        const double scannerAngle = std::fmod(visualTime_ * 2.0 * sim::constants::pi
                                               / scanPeriod,
                                               2.0 * sim::constants::pi)
            - sim::constants::pi * 0.5;
        for (int i = 18; i >= 0; --i) {
            const double angle = scannerAngle - static_cast<double>(i) * 0.035;
            const sf::Vector2f end(center.x + std::cos(angle) * radius,
                                   center.y + std::sin(angle) * radius);
            const sf::Uint8 alpha = static_cast<sf::Uint8>(12 + (18 - i) * 6);
            const sf::Vertex ray[]{sf::Vertex(center, sf::Color(55, 255, 150, 18)),
                                   sf::Vertex(end, sf::Color(55, 255, 150, alpha))};
            window_.draw(ray, 2, sf::Lines, sf::BlendAdd);
        }
        const sf::Vector2f scannerEnd(center.x + std::cos(scannerAngle) * radius,
                                      center.y + std::sin(scannerAngle) * radius);
        const sf::Vertex scanner[]{sf::Vertex(center, sf::Color(165, 255, 205, 80)),
                                   sf::Vertex(scannerEnd, sf::Color(120, 255, 180, 245))};
        window_.draw(scanner, 2, sf::Lines, sf::BlendAdd);

        std::size_t contactCount = 0;
        for (const auto& asteroid : simulation_.asteroids()) {
            const auto position = radarContactPosition(asteroid.body.position);
            if (!position) continue;
            ++contactCount;
            sf::Color color(150, 180, 160, 210);
            if (asteroid.motion == sim::AsteroidMotion::Inertial) {
                color = sf::Color(255, 185, 80, 230);
            } else if (asteroid.motion == sim::AsteroidMotion::Gravitating) {
                color = sf::Color(80, 205, 235, 230);
            }
            const bool selected = simulation_.selectedTarget() == asteroid.id;
            const float blipRadius = selected ? 4.0f : 2.3f;
            sf::CircleShape blip(blipRadius, 18);
            blip.setOrigin(blipRadius, blipRadius);
            blip.setPosition(*position);
            blip.setFillColor(selected ? sf::Color(255, 80, 75, 250) : color);
            window_.draw(blip, sf::BlendAdd);
            if (selected) {
                sf::CircleShape lock(7.0f, 24);
                lock.setOrigin(7.0f, 7.0f);
                lock.setPosition(*position);
                lock.setFillColor(sf::Color::Transparent);
                lock.setOutlineThickness(1.0f);
                lock.setOutlineColor(sf::Color(255, 105, 80, 230));
                window_.draw(lock);
            }
        }

        for (const auto& missile : simulation_.missiles()) {
            const auto position = radarContactPosition(missile.body.position);
            if (!position) continue;
            const sf::Color color = missile.type == sim::MissileType::Homing
                ? sf::Color(80, 235, 255, 245) : sf::Color(255, 215, 85, 235);
            sf::CircleShape blip(2.0f, 12);
            blip.setOrigin(2.0f, 2.0f);
            blip.setPosition(*position);
            blip.setFillColor(color);
            window_.draw(blip, sf::BlendAdd);
        }

        sf::ConvexShape ownShip(3);
        ownShip.setPoint(0, {center.x, center.y - 7.0f});
        ownShip.setPoint(1, {center.x + 5.0f, center.y + 6.0f});
        ownShip.setPoint(2, {center.x - 5.0f, center.y + 6.0f});
        ownShip.setFillColor(sf::Color(125, 255, 190));
        ownShip.setOutlineThickness(1.0f);
        ownShip.setOutlineColor(sf::Color(210, 255, 230));
        window_.draw(ownShip, sf::BlendAdd);

        drawText("РЛС  10 км", bounds.left + 5.0f, bounds.top + 8.0f, 15,
                 sf::Color(125, 245, 180));
        drawText("КОНТАКТЫ: " + std::to_string(contactCount),
                 bounds.left - 20.0f, bounds.top + bounds.height - 27.0f, 15,
                 sf::Color(95, 205, 150));
    }

    sf::FloatRect missilePanelBounds() const {
        const sf::Vector2u size = window_.getSize();
        constexpr float width = 430.0f;
        constexpr float rowHeight = 24.0f;
        const float height = 42.0f + rowHeight
            * static_cast<float>(simulation_.missiles().size());
        const float finalX = static_cast<float>(size.x) - width - 12.0f;
        const float x = finalX + static_cast<float>((1.0 - missilePanelOpen_) * (width + 20.0));
        const float y = std::max(322.0f, static_cast<float>(size.y) - height - 72.0f);
        return {x, y, width, height};
    }

    bool handleMissilePanelClick(const sf::Vector2i& mouse) {
        if (missilePanelOpen_ < 0.55 || simulation_.missiles().empty()) return false;
        const sf::FloatRect bounds = missilePanelBounds();
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        if (!bounds.contains(point)) return false;
        constexpr float rowHeight = 24.0f;
        const int row = static_cast<int>((point.y - bounds.top - 40.0f) / rowHeight);
        if (row >= 0 && row < static_cast<int>(simulation_.missiles().size())) {
            const sim::Missile& missile = simulation_.missiles()[static_cast<std::size_t>(row)];
            camera_.followMissile(missile.id, missile.body.position);
        }
        return true;
    }

    std::string guidanceLabel(const sim::Missile& missile) const {
        if (missile.type == sim::MissileType::Standard) {
            return missile.actualThrust > 0.0 ? "UNGUIDED" : "BALLISTIC";
        }
        switch (missile.guidanceState) {
            case sim::GuidanceState::Tracking: return "TRACKING";
            case sim::GuidanceState::Lost: return "LOST";
            case sim::GuidanceState::Ballistic: return "BALLISTIC";
            case sim::GuidanceState::None: return "NONE";
        }
        return "NONE";
    }

    void drawMissilePanel() {
        if (missilePanelOpen_ <= 0.01 || simulation_.missiles().empty()) return;
        const sf::FloatRect bounds = missilePanelBounds();
        drawPanel(bounds.left, bounds.top, bounds.width, bounds.height,
                  sf::Color(9, 16, 29, 235));
        drawText("АКТИВНЫЕ РАКЕТЫ", bounds.left + 12.0f, bounds.top + 8.0f, 16,
                 sf::Color(105, 220, 255));
        drawText("[M] скрыть", bounds.left + bounds.width - 86.0f,
                 bounds.top + 10.0f, 12, sf::Color(145, 160, 180));

        constexpr float rowHeight = 24.0f;
        for (std::size_t i = 0; i < simulation_.missiles().size(); ++i) {
            const sim::Missile& missile = simulation_.missiles()[i];
            const float y = bounds.top + 40.0f + static_cast<float>(i) * rowHeight;
            const bool followed = camera_.mode == CameraMode::FollowMissile
                && camera_.followedMissile == missile.id;
            if (followed || lastLaunchedMissile_ == missile.id) {
                sf::RectangleShape highlight({bounds.width - 12.0f, rowHeight - 2.0f});
                highlight.setPosition(bounds.left + 6.0f, y);
                highlight.setFillColor(followed ? sf::Color(35, 105, 130, 175)
                                                : sf::Color(42, 58, 78, 150));
                window_.draw(highlight);
            }

            const double initialFuel = missile.type == sim::MissileType::Homing ? 210.0 : 130.0;
            const int fuelPercent = static_cast<int>(std::round(100.0
                * missile.fuelMass / initialFuel));
            const std::string type = missile.type == sim::MissileType::Homing ? "HOM" : "STD";
            const std::string target = missile.target ? std::to_string(*missile.target) : "-";
            const std::string line = "#" + std::to_string(missile.id) + " " + type
                + "  F:" + std::to_string(fuelPercent) + "%  V:"
                + fixed(missile.body.velocity.length(), 0) + "  T:"
                + fixed(missile.age, 1) + "  ->" + target + "  " + guidanceLabel(missile);
            sf::Color color = sf::Color(205, 215, 225);
            if (missile.guidanceState == sim::GuidanceState::Tracking) color = sf::Color(80, 235, 255);
            if (missile.guidanceState == sim::GuidanceState::Lost) color = sf::Color(255, 145, 70);
            drawText(line, bounds.left + 10.0f, y + 2.0f, 12, color);
        }
    }

    std::string cameraModeLabel() const {
        switch (camera_.mode) {
            case CameraMode::FollowShip: return "КОРАБЛЬ";
            case CameraMode::Free: return "СВОБОДНАЯ";
            case CameraMode::FollowMissile: return "РАКЕТА";
        }
        return "?";
    }

    void drawHud() {
        const auto& ship = simulation_.spacecraft();
        const sf::Vector2u size = window_.getSize();
        drawPanel(12.0f, 12.0f, 370.0f, 242.0f, sf::Color(12, 18, 32, 220));
        drawText("КОРАБЛЬ", 24.0f, 18.0f, 18, sf::Color(120, 210, 255));
        drawText("HP: " + fixed(ship.hitPoints, 1) + " / 100", 24.0f, 45.0f, 15,
                 ship.hitPoints > 30.0 ? sf::Color(135, 240, 150) : sf::Color(255, 90, 90));
        drawText("Масса: " + fixed(ship.totalMass() / 1000.0, 2) + " т", 24.0f, 67.0f, 15);
        drawText("Топливо: " + fixed(ship.fuelMass / 1000.0, 2) + " т", 24.0f, 89.0f, 15);
        drawText("Скорость (отн.): " + fixed(ship.body.velocity.length(), 1) + " м/с",
                 24.0f, 111.0f, 15);
        drawText("Угловая скорость: " + fixed(ship.body.angularVelocity * 180.0
                 / sim::constants::pi, 2) + " град/с", 24.0f, 133.0f, 15);
        drawText("Ракеты: [1] " + std::to_string(ship.standardAmmo)
                 + "  [2] " + std::to_string(ship.homingAmmo), 24.0f, 155.0f, 15);
        const bool homing = simulation_.selectedWeapon() == sim::MissileType::Homing;
        drawText(std::string("Оружие: ") + (homing ? "САМОНАВОДЯЩАЯСЯ" : "ОБЫЧНАЯ"),
                 24.0f, 177.0f, 15, homing ? sf::Color(70, 235, 255) : sf::Color(255, 205, 80));
        std::string targetText = "Цель: нет";
        sf::Color targetColor(165, 175, 190);
        if (simulation_.selectedTarget()) {
            const bool inRange = simulation_.selectedTargetInRange();
            targetText = "Цель #" + std::to_string(*simulation_.selectedTarget()) + ": "
                + fixed(simulation_.selectedTargetDistance() / 1000.0, 2) + " км  "
                + (inRange ? "LOCKED" : "OUT OF RANGE");
            targetColor = inRange ? sf::Color(70, 225, 255) : sf::Color(255, 155, 55);
        }
        drawText(targetText, 24.0f, 199.0f, 15, targetColor);
        drawText("Камера: " + cameraModeLabel(), 24.0f, 221.0f, 15,
                 sf::Color(150, 190, 220));

        drawPanel(12.0f, static_cast<float>(size.y) - 66.0f, 540.0f, 52.0f,
                  sf::Color(12, 18, 32, 210));
        drawText("W/Q/E двигатели  Space пуск  ЛКМ цель  ПКМ камера  H помощь",
                 22.0f, static_cast<float>(size.y) - 55.0f, 14, sf::Color(195, 205, 220));
        drawText("Счёт: " + std::to_string(simulation_.score()) + "   Seed: "
                 + std::to_string(simulation_.seed()) + "   Zoom: " + fixed(zoom_, 5) + " px/m",
                 22.0f, static_cast<float>(size.y) - 34.0f, 13, sf::Color(150, 170, 195));

        if (diagnosticsVisible_) drawDiagnostics();
        if (helpVisible_) drawHelp();
        if (paused_) drawCenteredMessage("ПАУЗА", sf::Color(255, 220, 100));
        if (!ship.alive()) drawCenteredMessage("КОРАБЛЬ УНИЧТОЖЕН — R ДЛЯ ПЕРЕЗАПУСКА",
                                               sf::Color(255, 80, 80));
        if (statusTimer_ > 0.0) {
            drawText(statusMessage_, 390.0f, 18.0f, 17, sf::Color(255, 215, 100));
        }
    }

    void drawDiagnostics() {
        const sf::Vector2u size = window_.getSize();
        const float width = 420.0f;
        const float x = static_cast<float>(size.x) - width - 12.0f;
        drawPanel(x, 12.0f, width, 300.0f, sf::Color(10, 17, 31, 230));
        const auto& telemetry = simulation_.telemetry();
        const auto& ship = simulation_.spacecraft();
        drawText("F1 — ДИАГНОСТИКА", x + 14.0f, 20.0f, 17, sf::Color(130, 220, 255));
        drawText("Сила: " + engineering(telemetry.netForce.length(), "N"), x + 14.0f, 49.0f, 14);
        drawText("Ускорение: " + fixed(telemetry.acceleration.length(), 4) + " м/с²",
                 x + 14.0f, 70.0f, 14);
        drawText("Момент: " + engineering(telemetry.netTorque, "N·m"), x + 14.0f, 91.0f, 14);
        drawText("Угл. ускорение: " + fixed(telemetry.angularAcceleration, 5) + " рад/с²",
                 x + 14.0f, 112.0f, 14);
        drawText("Тяга Ц/Л/П: " + fixed(telemetry.centralThrust / 1000.0, 0) + " / "
                 + fixed(telemetry.leftThrust / 1000.0, 0) + " / "
                 + fixed(telemetry.rightThrust / 1000.0, 0) + " кН", x + 14.0f, 133.0f, 14);
        drawText("Сопло: " + fixed(ship.centralEngine.gimbalAngle * 180.0
                 / sim::constants::pi, 2) + "°", x + 14.0f, 154.0f, 14);
        drawText("g Сатурна: " + fixed(telemetry.saturnAcceleration.length(), 7) + " м/с²",
                 x + 14.0f, 175.0f, 14, sf::Color(255, 215, 100));
        drawText("g Пана: " + fixed(telemetry.panAcceleration.length(), 10) + " м/с²",
                 x + 14.0f, 196.0f, 14, sf::Color(100, 215, 255));
        drawText(std::string("Пан [G]: ") + (simulation_.panGravityEnabled() ? "ВКЛ" : "ВЫКЛ"),
                 x + 14.0f, 217.0f, 14);
        drawText("Орбитальная скорость системы: " + fixed(simulation_.referenceFrameSpeed() / 1000.0, 3)
                 + " км/с", x + 14.0f, 238.0f, 14);
        drawText("dt: 1/120 с   FPS: " + fixed(fps_, 0), x + 14.0f, 259.0f, 14);
        drawText("Астероиды/ракеты: " + std::to_string(simulation_.asteroids().size()) + " / "
                 + std::to_string(simulation_.missiles().size()), x + 14.0f, 280.0f, 14);
    }

    void drawHelp() {
        const sf::Vector2u size = window_.getSize();
        const float width = 470.0f;
        const float height = 240.0f;
        const float x = 0.5f * (size.x - width);
        const float y = 0.5f * (size.y - height);
        drawPanel(x, y, width, height, sf::Color(8, 13, 25, 240));
        drawText("УПРАВЛЕНИЕ", x + 18.0f, y + 12.0f, 20, sf::Color(120, 215, 255));
        drawText("W — центральный двигатель", x + 18.0f, y + 48.0f, 15);
        drawText("Q / E — левый / правый двигатели", x + 18.0f, y + 72.0f, 15);
        drawText("A / D — отклонение центрального сопла", x + 18.0f, y + 96.0f, 15);
        drawText("1 / 2, Space — тип ракеты и пуск", x + 18.0f, y + 120.0f, 15);
        drawText("ЛКМ цель; ПКМ/стрелки камера; колесо масштаб", x + 18.0f, y + 144.0f, 15);
        drawText("C режим камеры   Home корабль   M панель ракет", x + 18.0f, y + 168.0f, 15);
        drawText("P пауза  R сброс  N новая сцена  G Пан  F1 диагностика", x + 18.0f, y + 198.0f, 15,
                 sf::Color(170, 190, 215));
    }

    void drawCenteredMessage(const std::string& message, sf::Color color) {
        if (!fontLoaded_) return;
        sf::Text text;
        text.setFont(font_);
        text.setString(utf8(message));
        text.setCharacterSize(24);
        text.setFillColor(color);
        const sf::FloatRect bounds = text.getLocalBounds();
        const sf::Vector2f center = screenCenter();
        text.setPosition(center.x - bounds.width * 0.5f, center.y - 70.0f);
        window_.draw(text);
    }

    struct Star { float x; float y; float brightness; };

    sf::RenderWindow window_;
    sim::Simulation simulation_;
    CameraController camera_;
    sf::Font font_;
    sf::Texture shipTexture_;
    sf::Texture homingMissileTexture_;
    sf::Texture standardMissileTexture_;
    bool fontLoaded_{false};
    bool shipTextureLoaded_{false};
    bool homingMissileTextureLoaded_{false};
    bool standardMissileTextureLoaded_{false};
    bool paused_{false};
    bool diagnosticsVisible_{false};
    bool helpVisible_{false};
    bool rightMouseDragging_{false};
    bool missilePanelHidden_{false};
    bool shipWasAlive_{true};
    sf::Vector2i lastDragMouse_{};
    std::optional<sim::EntityId> lastLaunchedMissile_;
    double zoom_{1.0};
    const double minimumZoom_{2.0e-6};
    const double maximumZoom_{6.0};
    double fps_{0.0};
    double visualTime_{0.0};
    double missilePanelOpen_{0.0};
    double damageEmissionAccumulator_{0.0};
    std::array<double, 3> engineEmissionAccumulators_{};
    double statusTimer_{0.0};
    std::string statusMessage_;
    std::vector<Star> stars_;
    std::vector<EffectParticle> effectParticles_;
    std::mt19937 effectRandom_{7357};
    std::uniform_real_distribution<double> particleJitter_{-1.0, 1.0};
    std::uniform_real_distribution<double> particleLifetime_{0.0, 1.0};
    std::uniform_real_distribution<double> particleAngle_{0.0, 2.0 * sim::constants::pi};
};

} // namespace

int main() {
    try {
        Application application;
        return application.run();
    } catch (const std::exception& exception) {
        std::cerr << "Fatal error: " << exception.what() << '\n';
        return 1;
    }
}
