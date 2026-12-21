#include "app/application.hpp"
#include <algorithm>
#include <cmath>
#include <random>

void Application::spawn_burst(const sim::SimulationEvent& event, int count, sf::Color color,
                double speed, double lifetime, double size) {
    // Разбрасываем частицы в случайных направлениях
    for (int i = 0; i < count; ++i) {
        const double angle = effect_angle(effect_random);
        const double factor = 0.25 + 0.75 * effect_unit(effect_random);
        EffectParticle particle;
        particle.current_system_id = event.current_system_id;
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
void Application::update_effects(double dt) {
    // Частицы не влияют на физику
    for (const auto& event : simulation_state.consume_events()) {
        if (event.current_system_id
            != simulation_state.active_star_system_id_value()) {
            continue;
        }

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
    // Двигаем и плавно тормозим живые частицы
    for (auto& particle : particles) {
        particle.age += dt;
        particle.position += particle.velocity * dt;
        particle.velocity *= std::pow(0.45, dt);
    }
    // Удаляем завершившиеся эффекты
    particles.erase(std::remove_if(particles.begin(), particles.end(),
        [](const EffectParticle& particle) { return particle.age >= particle.lifetime; }),
        particles.end());
}
