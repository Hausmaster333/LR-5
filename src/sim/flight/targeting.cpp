#include "sim/flight/targeting.hpp"
#include "sim/simulation.hpp"

#include <cmath>
#include <utility>

namespace sim {

std::optional<TargetMotion> track_target(const WorldRegistry& world, std::uint32_t actor,
        std::uint32_t system, std::optional<std::uint32_t> target) {
    if (!target || actor == *target) return std::nullopt;
    const auto entity = world.resolve(*target);
    const auto* address = world.try_get<Location>(entity);
    const auto* local = address ? std::get_if<InSystem>(&address->value) : nullptr;
    if (!local || local->system != system) return std::nullopt;
    const auto* motion = world.try_get<Kinematics>(entity);
    if (!motion) return std::nullopt;
    if (const auto* orbit = world.try_get<AsteroidOrbit>(entity)) {
        if (!world.get<ObjectLife>(entity).alive) return std::nullopt;
        return TargetMotion{*motion, orbit->motion == AsteroidMotion::Gravitating};
    }
    const auto* health = world.try_get<Health>(entity);
    if (!world.try_get<Hull>(entity) || (health && health->hit_points <= 0)) return std::nullopt;
    return TargetMotion{*motion, true};
}

TargetSelectionResult Simulation::select_target(const Vec2& point, double radius) {
    const auto* pilot = active_pilot();
    if (!pilot || !pilot->physically_present() || !std::isfinite(radius) || radius < 0)
        return {TargetSelectionStatus::Empty, {}, 0};
    const auto& world = world_entities();
    std::optional<std::uint32_t> best;
    const auto consider = [&](std::uint32_t id) {
        const auto candidate = track_target(world, pilot->id, pilot->current_system_id, id);
        if (!candidate) return;
        const double distance = (candidate->motion.position - point).length();
        if (distance < radius || (distance == radius && (!best || id < *best))) {
            best = id;
            radius = distance;
        }
    };
    for (const auto& asteroid : std::as_const(asteroid_list)) consider(asteroid.id);
    for (auto [entity, hull, identity] : world.view<Hull, Identity>()) consider(identity.id);
    if (best) return select_target(*best);
    clear_target();
    return {TargetSelectionStatus::Empty, {}, 0};
}

TargetSelectionResult Simulation::select_target(std::uint32_t target_id) {
    return select_target_for(active_spacecraft_id, target_id);
}

TargetSelectionResult Simulation::select_target_for(std::uint32_t actor, std::uint32_t target_id) {
    auto& world = world_entities();
    const auto entity = world.resolve(actor);
    auto* lock = world.try_get<TargetLock>(entity);
    const auto* health = world.try_get<Health>(entity);
    auto* location = world.try_get<Location>(entity);
    if (!lock || !location || (health && health->hit_points <= 0) ||
        std::holds_alternative<InTransit>(location->value)) return {TargetSelectionStatus::Empty, {}, 0};
    const auto target = track_target(world, actor, SystemAddress<false>{*location, world}, target_id);
    if (!target) return {TargetSelectionStatus::Empty, {}, 0};
    const auto* sensors = world.try_get<SensorCoverage>(entity);
    const double distance = (target->motion.position - world.get<Kinematics>(entity).position).length();
    if (!sensors || sensors->target_acquisition_range <= 0 || distance > sensors->target_acquisition_range)
        return {TargetSelectionStatus::OutOfRange, target_id, distance};
    lock->selected_target = target_id;
    return {TargetSelectionStatus::Acquired, target_id, distance};
}

void Simulation::clear_target() {
    if (auto* lock = world_entities().try_get<TargetLock>(world_entities().resolve(active_spacecraft_id)))
        lock->selected_target.reset();
}

static std::optional<double> lock_distance(const WorldRegistry& world, const SpacecraftRead* ship) {
    if (!ship || !ship->physically_present()) return std::nullopt;
    const auto target = track_target(world, ship->id, ship->current_system_id, ship->selected_target);
    if (!target) return std::nullopt;
    return (target->motion.position - ship->body.position).length();
}

double Simulation::selected_target_distance() const {
    return lock_distance(world_entities(), active_pilot()).value_or(0.0);
}

bool Simulation::selected_target_in_range() const {
    const auto* ship = active_pilot();
    const auto distance = lock_distance(world_entities(), ship);
    return distance && *distance <= ship->target_acquisition_range;
}

} // namespace sim
