#include "sim/world/celestial_objects.hpp"

namespace sim {

template <>
void ObjectCollection<CelestialBody, CelestialView>::publish(WorldRegistry& owner, ecs::Entity entity,
    CelestialBody object) {
    const auto parent = object.parent_body_id ? owner.resolve(*object.parent_body_id) : ecs::null_entity;
    if (object.parent_body_id && parent == ecs::null_entity) throw std::invalid_argument("world: unknown orbital parent");
    owner.emplace<LocalOrbit>(entity, LocalOrbit{parent, object.orbit});
    owner.emplace<CelestialAppearance>(entity, CelestialAppearance{std::move(object.name), object.type,
        object.radius, object.color, object.environment});
    object.body.mass = object.mass;
    owner.add_body(entity, object.body, object.previous_position);
}

template <>
void ObjectCollection<NavigationBeacon, BeaconView>::publish(WorldRegistry& owner, ecs::Entity entity,
    NavigationBeacon object) {
    const auto parent = owner.resolve(object.parent_body_id);
    if (parent == ecs::null_entity) throw std::invalid_argument("world: unknown beacon parent");
    owner.emplace<LocalOrbit>(entity, LocalOrbit{parent, object.orbit});
    owner.emplace<BeaconParameters>(entity, BeaconParameters{std::move(object.name), object.type,
        object.activation_radius, object.safe_exit_radius, object.jump_available});
    owner.add_body(entity, object.body, object.previous_position);
}

template <bool ReadOnly>
static CelestialView<ReadOnly> project_celestial(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    const auto& identity = owner.template get<Identity>(entity);
    const auto& orbit = owner.template get<LocalOrbit>(entity);
    auto& appearance = owner.template get<CelestialAppearance>(entity);
    const auto* parent = owner.template try_get<Identity>(orbit.parent);
    auto& history = owner.template get<PreviousTransform>(entity);
    const auto body = WorldRegistry::body<ReadOnly>(owner, entity);
    return {identity.id, appearance.name, appearance.type, {parent ? &parent->id : nullptr},
        body.mass, appearance.radius, orbit.elements, body, history.position, history.angle, appearance.color, appearance.environment};
}

template <bool ReadOnly>
static BeaconView<ReadOnly> project_beacon(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    const auto& identity = owner.template get<Identity>(entity);
    const auto& orbit = owner.template get<LocalOrbit>(entity);
    auto& parameters = owner.template get<BeaconParameters>(entity);
    auto& history = owner.template get<PreviousTransform>(entity);
    return {identity.id, parameters.name, owner.template get<Identity>(orbit.parent).id, parameters.type,
        orbit.elements, WorldRegistry::body<ReadOnly>(owner, entity), history.position, history.angle,
        parameters.activation_radius, parameters.safe_exit_radius, parameters.jump_available,
        parameters.installations};
}

template <>
template <>
CelestialWrite ObjectCollection<CelestialBody, CelestialView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_celestial<false>(owner, entity);
}

template <>
template <>
CelestialRead ObjectCollection<CelestialBody, CelestialView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
    return project_celestial<true>(owner, entity);
}

template <>
template <>
BeaconWrite ObjectCollection<NavigationBeacon, BeaconView>::project<false>(WorldRegistry& owner, ecs::Entity entity) {
    return project_beacon<false>(owner, entity);
}

template <>
template <>
BeaconRead ObjectCollection<NavigationBeacon, BeaconView>::project<true>(const WorldRegistry& owner, ecs::Entity entity) {
    return project_beacon<true>(owner, entity);
}

WorldSystem::WorldSystem(WorldRegistry& owner, StarSystem description)
    : id(description.id), name(std::move(description.name)),
      interstellar_position_ly(description.interstellar_position_ly),
      asteroid_field(description.asteroid_field), last_asteroid_maintenance_time(description.last_asteroid_maintenance_time),
      orbital_regions(std::move(description.orbital_regions)) {
    // Регистрация всех ID предшествует разрешению орбитальных родителей.
    for (const auto& body : description.celestial_bodies) owner.create(body.id);
    for (auto& body : description.celestial_bodies) {
        const auto entity = owner.resolve(body.id);
        owner.emplace<Location>(entity, Location{InSystem{id}});
        celestial_bodies.insert_registered(owner, entity, std::move(body));
    }
    for (auto& beacon : description.navigation_beacons) {
        const auto entity = owner.create(beacon.id);
        owner.emplace<Location>(entity, Location{InSystem{id}});
        navigation_beacons.insert_registered(owner, entity, std::move(beacon));
    }
}

WorldSystem::WorldSystem(WorldRegistry& owner, const WorldSystem& source)
    : id(source.id), name(source.name), interstellar_position_ly(source.interstellar_position_ly),
      asteroid_field(source.asteroid_field), last_asteroid_maintenance_time(source.last_asteroid_maintenance_time),
      orbital_regions(source.orbital_regions) {
    celestial_bodies.restore(owner, source.celestial_bodies);
    navigation_beacons.restore(owner, source.navigation_beacons);
}

WorldUniverse::WorldUniverse(WorldRegistry& owner, Universe description)
    : navigation_network(std::move(description.navigation_network)) {
    galaxies.reserve(description.galaxies.size());
    for (auto& galaxy : description.galaxies) {
        auto& next = galaxies.emplace_back(WorldGalaxy{galaxy.id, std::move(galaxy.name), galaxy.universe_position_ly, {}});
        next.star_systems.reserve(galaxy.star_systems.size());
        for (auto& system : galaxy.star_systems) next.star_systems.emplace_back(owner, std::move(system));
    }
}

WorldUniverse::WorldUniverse(WorldRegistry& owner, const WorldUniverse& source)
    : navigation_network(source.navigation_network) {
    galaxies.reserve(source.galaxies.size());
    for (const auto& galaxy : source.galaxies) {
        auto& next = galaxies.emplace_back(WorldGalaxy{galaxy.id, galaxy.name, galaxy.universe_position_ly, {}});
        next.star_systems.reserve(galaxy.star_systems.size());
        for (const auto& system : galaxy.star_systems) next.star_systems.emplace_back(owner, system);
    }
}

const CelestialRead* find_celestial_body(const WorldSystem& system, std::uint32_t body_id) {
    const auto found = std::ranges::find(system.celestial_bodies, body_id, [](const auto& body) { return body.id; });
    return found == system.celestial_bodies.end() ? nullptr : &*found;
}

CelestialWrite* find_celestial_body(WorldSystem& system, std::uint32_t body_id) {
    const auto found = std::ranges::find(system.celestial_bodies, body_id, [](const auto& body) { return body.id; });
    return found == system.celestial_bodies.end() ? nullptr : &*found;
}

} // namespace sim
