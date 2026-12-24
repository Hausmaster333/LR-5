#include "sim/world/celestial_objects.hpp"
#include "sim/models/assembly.hpp"

#include <stdexcept>

namespace sim {

template <>
void ObjectCollection<Asteroid, AsteroidView>::publish(WorldRegistry& owner, ecs::Entity entity, Asteroid object) {
    // Представление заимствует ID родителя до конца жизни астероида.
    // Динамический сосед может исчезнуть раньше него.
    const auto parent = owner.resolve(object.orbit_parent_body_id);
    if (object.orbit_parent_body_id) {
        const auto* location = owner.try_get<Location>(parent);
        const auto* system = location ? std::get_if<InSystem>(&location->value) : nullptr;
        if (!owner.try_get<CelestialAppearance>(parent) || !system || system->system != object.current_system_id) {
            throw std::invalid_argument("world: asteroid parent must be a celestial body in the same system");
        }
    }
    owner.emplace<Location>(entity, Location{InSystem{object.current_system_id}});
    owner.add_body(entity, object.body, object.previous_position);
    owner.emplace<AsteroidOrbit>(entity, AsteroidOrbit{
        object.motion, parent, object.orbital_anchor, object.anchor_time
    });
    owner.emplace<AsteroidShape>(entity, AsteroidShape{object.radius, object.density, object.geometry_seed});
    owner.emplace<AsteroidContacts>(entity, AsteroidContacts{object.last_ship_hit_time, object.shield_affected});
    owner.emplace<ObjectLife>(entity, ObjectLife{object.alive});
}

template <bool ReadOnly>
static AsteroidView<ReadOnly> project_asteroid(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    const auto& identity = owner.template get<Identity>(entity);
    const auto& location = std::get<InSystem>(owner.template get<Location>(entity).value);
    auto& previous = owner.template get<PreviousTransform>(entity);
    auto& asteroid_orbit = owner.template get<AsteroidOrbit>(entity);
    auto& asteroid_shape = owner.template get<AsteroidShape>(entity);
    auto& asteroid_contacts = owner.template get<AsteroidContacts>(entity);
    auto& object_life = owner.template get<ObjectLife>(entity);
    return {
        identity.id, location.system, WorldRegistry::body<ReadOnly>(owner, entity), previous.position,
        previous.angle,
        asteroid_orbit.motion, owner.identity_of(asteroid_orbit.parent), asteroid_orbit.orbital_anchor,
        asteroid_orbit.anchor_time,
        asteroid_shape.radius, asteroid_shape.density, asteroid_shape.geometry_seed,
        asteroid_contacts.last_ship_hit_time, asteroid_contacts.shield_affected,
        object_life.alive
    };
}

template <>
template <>
AsteroidWrite ObjectCollection<Asteroid, AsteroidView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_asteroid<false>(owner, entity);
}

template <>
template <>
AsteroidRead ObjectCollection<Asteroid, AsteroidView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
    return project_asteroid<true>(owner, entity);
}

void instantiate(WorldRegistry& world, ecs::Entity root, const MissileSeries& model) {
    const auto& spec = model.specification;
    world.emplace<MunitionOwner>(root);
    world.emplace<MissileMotor>(root, MissileMotor{
        spec.dry_mass(), spec.fuel_mass, spec.maximum_thrust, spec.specific_impulse, 0
    });
    world.emplace<MissileGuidance>(root, MissileGuidance{
        model.type, spec.seeker_range, spec.turn_rate, {}, GuidanceState::None
    });
    world.emplace<MunitionLifetime>(root, MunitionLifetime{0, spec.lifetime});
    world.emplace<MissileShape>(root, MissileShape{spec.collision_radius, spec.heavy_sprite});
    world.emplace<ObjectLife>(root, ObjectLife{true});
}

template <bool ReadOnly>
static MissileView<ReadOnly> project_missile(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    const auto& identity = owner.template get<Identity>(entity);
    const auto& location = std::get<InSystem>(owner.template get<Location>(entity).value);
    auto& previous = owner.template get<PreviousTransform>(entity);
    auto& munition_owner = owner.template get<MunitionOwner>(entity);
    auto& missile_motor = owner.template get<MissileMotor>(entity);
    auto& missile_guidance = owner.template get<MissileGuidance>(entity);
    auto& munition_lifetime = owner.template get<MunitionLifetime>(entity);
    auto& missile_shape = owner.template get<MissileShape>(entity);
    auto& object_life = owner.template get<ObjectLife>(entity);
    return {
        identity.id, location.system, WorldRegistry::body<ReadOnly>(owner, entity), previous.position,
        previous.angle,
        munition_owner.id,
        missile_motor.dry_mass, owner.template get<AssemblyResources>(entity).totals.fuel, missile_motor.initial_fuel_mass,
        missile_motor.maximum_thrust, missile_motor.specific_impulse, missile_motor.actual_thrust,
        missile_guidance.type, missile_guidance.seeker_range, missile_guidance.turn_rate, missile_guidance.target,
        missile_guidance.guidance_state,
        munition_lifetime.age, munition_lifetime.lifetime,
        missile_shape.collision_radius, missile_shape.heavy_sprite,
        object_life.alive
    };
}

template <>
template <>
MissileWrite ObjectCollection<Missile, MissileView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_missile<false>(owner, entity);
}

template <>
template <>
MissileRead ObjectCollection<Missile, MissileView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
    return project_missile<true>(owner, entity);
}

void instantiate(WorldRegistry& world, ecs::Entity root, const ProjectileSeries& model) {
    world.emplace<MunitionOwner>(root);
    world.emplace<MunitionLifetime>(root, MunitionLifetime{0, model.lifetime});
    world.emplace<ProjectileShape>(root, ProjectileShape{model.radius});
    world.emplace<ObjectLife>(root, ObjectLife{true});
}

template <bool ReadOnly>
static ProjectileView<ReadOnly> project_projectile(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    const auto& identity = owner.template get<Identity>(entity);
    const auto& location = std::get<InSystem>(owner.template get<Location>(entity).value);
    auto& previous = owner.template get<PreviousTransform>(entity);
    auto& munition_owner = owner.template get<MunitionOwner>(entity);
    auto& munition_lifetime = owner.template get<MunitionLifetime>(entity);
    auto& projectile_shape = owner.template get<ProjectileShape>(entity);
    auto& object_life = owner.template get<ObjectLife>(entity);
    return {
        identity.id, location.system, WorldRegistry::body<ReadOnly>(owner, entity), previous.position,
        previous.angle,
        munition_owner.id,
        munition_lifetime.age, munition_lifetime.lifetime,
        projectile_shape.radius,
        object_life.alive
    };
}

template <>
template <>
ProjectileWrite ObjectCollection<Projectile, ProjectileView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_projectile<false>(owner, entity);
}

template <>
template <>
ProjectileRead ObjectCollection<Projectile, ProjectileView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
    return project_projectile<true>(owner, entity);
}

} // namespace sim
