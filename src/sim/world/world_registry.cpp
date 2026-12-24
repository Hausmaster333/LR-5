#include "sim/models/assembly.hpp"
#include "sim/world/world_registry.hpp"

#include <stdexcept>

namespace sim {

WorldRegistry::WorldRegistry(const WorldRegistry& other)
    : registry(other.registry->snapshot()), entities(other.entities) {}

WorldRegistry::Insertion::Insertion(WorldRegistry& world) : owner(world) {
    if (owner.staged_entities) throw std::logic_error("world insertion already open");
    owner.staged_entities = &staged;
}

WorldRegistry::Insertion::~Insertion() {
    owner.staged_entities = nullptr;
    if (!committed) {
        for (auto entity = staged.rbegin(); entity != staged.rend(); ++entity) owner.revoke(*entity);
    }
}

ecs::Entity WorldRegistry::resolve(std::uint32_t id) const noexcept {
    const auto found = entities.find(id);
    return found == entities.end() ? ecs::null_entity : found->second;
}

const std::uint32_t& WorldRegistry::identity_of(ecs::Entity entity) const noexcept {
    static constexpr std::uint32_t absent{};
    const auto* identity = registry->try_get<Identity>(entity);
    return identity ? identity->id : absent;
}

ecs::Entity WorldRegistry::create(std::uint32_t id) {
    if (!id || entities.contains(id)) throw std::invalid_argument("world: duplicate or zero object ID");
    const auto entity = registry->create();
    try {
        registry->emplace<Identity>(entity, Identity{id});
        entities.emplace(id, entity);
        if (staged_entities) staged_entities->push_back(entity);
    } catch (...) {
        entities.erase(id);
        registry->destroy(entity);
        throw;
    }
    return entity;
}

void WorldRegistry::destroy(std::uint32_t id) {
    destroy(resolve(id));
}

void WorldRegistry::destroy(ecs::Entity entity) {
    if (const auto* modules = registry->try_get<MountedModules>(entity)) {
        for (auto child : modules->children) destroy(child);
    }
    revoke(entity);
}

void WorldRegistry::revoke(ecs::Entity entity) {
    if (const auto* identity = registry->try_get<Identity>(entity)) {
        const auto id = identity->id;
        registry->destroy(entity);
        entities.erase(id);
    } else {
        registry->destroy(entity);
    }
}

ecs::Entity WorldRegistry::create_module() {
    const auto entity = registry->create();
    try {
        if (staged_entities) staged_entities->push_back(entity);
    } catch (...) {
        registry->destroy(entity);
        throw;
    }
    return entity;
}

void WorldRegistry::add_body(ecs::Entity entity, const RigidBody2D& body, Vec2 previous_position) {
    emplace<Kinematics>(entity, Kinematics{body.position, body.velocity, body.angle, body.angular_velocity});
    emplace<RigidBody>(entity, RigidBody{body.mass, body.inertia, body.accumulated_force, body.accumulated_torque});
    emplace<PreviousTransform>(entity, PreviousTransform{previous_position, body.angle});
}

} // namespace sim
