#include "sim/agents/agent_simulation.hpp"
#include "../physics/sweep.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>

namespace sim {

namespace {

constexpr double horizon = 5.0;
constexpr double release_factor = 1.5;
// Буфер зависит от размера корпуса, но не растёт до планетарных масштабов.
double protected_radius(double radius) {
    return radius + std::min(0.15 * radius, 10.0);
}

struct Track {
    Vec2 low, high;
    Vec2 position, velocity;
    double radius;
    double radar;
    std::uint32_t id;
    std::optional<std::uint32_t> passing;
};

struct Traffic {
    std::vector<Track> tracks;
    Vec2 drift, low, high;
    bool observed{};
    bool relative_motion{};
    double reach{};

    void add(std::uint32_t id, Vec2 p, Vec2 v, double radius, double radar = 0,
             std::optional<std::uint32_t> passing = {}) {
        if (tracks.empty()) {
            drift = v;
            low = high = p;
        }
        low = {std::min(low.x, p.x), std::min(low.y, p.y)};
        high = {std::max(high.x, p.x), std::max(high.y, p.y)};
        observed |= radar > 0;
        const auto q = p + (v - drift) * horizon;
        relative_motion |= q.x != p.x || q.y != p.y;
        reach = std::max(reach, radar + radius);
        const double r = protected_radius(radius) * release_factor;
        tracks.push_back({{std::min(p.x, q.x) - r, std::min(p.y, q.y) - r},
                          {std::max(p.x, q.x) + r, std::max(p.y, q.y) + r},
                          p, v, radius, radar, id, passing});
    }
};

struct Threat {
    double seconds;
    std::uint32_t obstacle;
    Vec2 acceleration;
};

// Скорости относительные. На встречных курсах оба пилота выбирают
// одну сторону по ходу движения, поэтому в мировых осях расходятся.
std::optional<Threat> predict(const Track& ship, const Track& other) {
    if (ship.radar <= 0 || ship.id == other.id) return {};
    const auto offset = other.position - ship.position;
    const auto distance2 = offset.length_squared();
    const double range = ship.radar + other.radius;
    if (distance2 > range * range) return {};
    const auto velocity = ship.velocity - other.velocity;
    const auto closing = dot(velocity, offset);
    if (closing <= 0) return {};
    const auto speed2 = velocity.length_squared();
    const auto radius = protected_radius(ship.radius) + protected_radius(other.radius);
    const double closest = closing / speed2;
    const auto miss = offset - velocity * closest;
    const auto chord2 = radius * radius - miss.length_squared();
    const double entry = chord2 > 0 ? std::max(0.0, (distance2 - radius * radius) /
        (closing + std::sqrt(chord2 * speed2))) : std::numeric_limits<double>::infinity();
    if (entry > horizon) {
        // Безопасная касательная уже достигнута. Пока не миновали препятствие,
        // возвращение на курс снова направило бы носитель в ту же точку.
        const auto nearest = offset - velocity * std::min(horizon, closest);
        if (ship.passing == other.id && nearest.length_squared() < radius * radius * release_factor * release_factor)
            return Threat{closest, other.id, {}};
        return {};
    }

    auto side = perpendicular(velocity) / std::sqrt(speed2);
    if (dot(side, offset) > 1e-6) side = -side;
    // Уходим в сторону свободного прохода. При малом запасе времени
    // добавляем торможение. Реальная тяга и расход ограничены двигателями.
    const auto away = -offset / std::sqrt(distance2);
    const auto direction = (side + away / (1.0 + entry)).normalized();
    const double deficit = radius - miss.length();
    const double time = std::max(closest, constants::fixed_time_step);
    const double acceleration = std::max(3.0, 4 * deficit / (time * time));
    return Threat{entry, other.id, direction * acceleration};
}

} // namespace

void AgentSimulation::avoid_collisions() {
    // Команда действует один шаг. Повторный такт ИИ до шага физики
    // тоже должен отозвать старую тягу при передаче управления.
    simulation.civilian_acceleration.clear();
    if (missions.index().empty()) {
        last_safety_scan.reset();
        collision_alerts.clear();
        return;
    }

    // Обзор на 20 Гц независим от частоты GOAP и сна разведчиков.
    // После обнаружения угрозы управление уточняется каждый физический тик.
    constexpr auto scan_period = travel::ticks_per_second / 20;
    if (collision_alerts.empty() && last_safety_scan && now - *last_safety_scan < scan_period) return;
    last_safety_scan = now;

    std::unordered_map<std::uint32_t, Traffic> systems;
    // Готовые представления ссылаются на ECS. Права управления читаем
    // только для реальных угроз, без поиска каждого ID в реестре агентов.
    for (const auto& ship : simulation.spacecrafts()) {
        if (!ship.physically_present() || ship.docked() || ship.colliders.empty()) continue;
        auto& traffic = systems[ship.current_system_id];
        const double radar = ship.warp_drive.active() || ship.docking_assist ? 0 : ship.radar_range;
        std::optional<std::uint32_t> passing;
        if (!collision_alerts.empty()) {
            const auto prior = collision_alerts.find(ship.id);
            if (prior != collision_alerts.end() && prior->second.maneuvering) passing = prior->second.obstacle;
        }
        for (const auto& circle : ship.colliders) {
            const auto local = circle.local_center - ship.assembly_mass.center;
            const auto arm = local.length_squared() == 0 ? Vec2{} : rotated(local, ship.body.angle);
            traffic.add(ship.id, ship.body.position + arm, ship.body.velocity + perpendicular(arm) * ship.body.angular_velocity,
                        circle.radius, radar, passing);
        }
    }
    collision_alerts.clear();
    const auto& world = std::as_const(simulation).world_entities();
    for (auto [entity, identity, address, motion, mass, shape, ballistic] :
         world.view<Identity, Location, Kinematics, AssemblyMass, CollisionShape, BallisticMotion>()) {
        const auto* local = std::get_if<InSystem>(&address.value);
        if (!local || !systems.contains(local->system)) continue;
        const auto* health = world.try_get<Health>(entity);
        if (health && health->hit_points <= 0) continue;
        for (const auto& circle : shape.colliders) {
            const auto arm = rotated(circle.local_center - mass.center, motion.angle);
            systems.at(local->system).add(identity.id, motion.position + arm,
                motion.velocity + perpendicular(arm) * motion.angular_velocity, circle.radius);
        }
    }
    for (const auto& station : simulation.stations()) {
        const auto group = systems.find(station.current_system_id);
        if (group == systems.end() || !group->second.observed) continue;
        for (const auto& circle : station.colliders) {
            const auto p = station.world_point(circle.local_center);
            group->second.add(station.id, p, station.body.velocity +
                perpendicular(p - station.body.position) * station.body.angular_velocity, circle.radius);
        }
    }
    for (const auto& rock : simulation.asteroids()) {
        const auto group = systems.find(rock.current_system_id);
        if (rock.alive && group != systems.end() && group->second.observed)
            group->second.add(rock.id, rock.body.position, rock.body.velocity, rock.radius);
    }

    // Сначала оцениваем одно и то же состояние для всех, затем выдаём
    // максимум одну команду на борт. Спящий планировщик тоже защищён.
    std::unordered_map<std::uint32_t, Threat> threats;
    const auto consider = [&](const Track& ship, const Track& other) {
        const auto risk = predict(ship, other);
        if (!risk) return;
        auto [it, inserted] = threats.try_emplace(ship.id, *risk);
        const auto priority = [](const Threat& item) {
            return std::tuple{item.acceleration.length_squared() == 0, item.seconds, item.obstacle};
        };
        if (!inserted && priority(*risk) < priority(it->second)) it->second = *risk;
    };
    for (auto& [id, traffic] : systems) {
        if (!traffic.observed) continue;
        // Крупное тело видно по расстоянию до поверхности. Далёкие тела
        // не должны растягивать интервалы всей системы.
        if (const auto* system = simulation.find_star_system(id)) {
            for (const auto& body : system->celestial_bodies) {
                const auto p = body.body.position;
                const double range = body.radius + traffic.reach;
                if (p.x + range < traffic.low.x || p.x - range > traffic.high.x ||
                    p.y + range < traffic.low.y || p.y - range > traffic.high.y) continue;
                traffic.add(body.id, p, body.body.velocity, body.radius);
            }
        }
        if (!traffic.relative_motion) continue;
        const auto span = traffic.high - traffic.low;
        visit_sweep_pairs(traffic.tracks, span.y > span.x, [](const Track& track) { return track.id; },
            [&](const Track& a, const Track& b) {
                consider(a, b);
                consider(b, a);
            });
    }
    for (const auto& [id, threat] : threats) {
        const auto agent = runtime.agents().find(id);
        if (!agent || agent->control.permit().owner != agents::Controller::Agent) continue;
        const auto* ship = simulation.find_spacecraft(id);
        if (!ship || ship->docking_assist || ship->warp_drive.active()) continue;
        // Самосохранение имеет приоритет над эксплуатационным запасом топлива.
        const bool accepted = simulation.queue_civilian_acceleration(id, threat.acceleration, 0);
        collision_alerts.emplace(id, CollisionAlert{threat.obstacle, threat.seconds, accepted});
        auto& execution = missions.at(id).execution;
        if (execution.approach_started) {
            ++*execution.approach_started;
            ++execution.last_progress;
        }
        awaken(id);
    }
}

} // namespace sim
