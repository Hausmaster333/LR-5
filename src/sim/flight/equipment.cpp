#include "sim/flight/flight_objects.hpp"

namespace sim {

static ecs::Entity add_engine(WorldRegistry& owner, ecs::Entity parent, Engine module) {
    const auto entity = owner.create_module();
    try {
        owner.emplace<Location>(entity, Location{Contained{parent}});
        owner.emplace<Attachment>(entity, Attachment{module.local_position});
        owner.emplace<AssemblyAttachment>(entity, AssemblyAttachment{module.local_position});
        owner.emplace<ModuleSpecification<EngineSpecification>>(entity, std::make_shared<const EngineSpecification>(EngineSpecification{
            std::move(module.name), module.role, module.maximum_thrust, module.specific_impulse,
            module.maximum_gimbal, module.reverse_capable, module.reverse_thrust_factor
        }));
        owner.emplace<EngineThrust>(entity, EngineThrust{
            module.gimbal_angle, module.active, module.actual_thrust, module.reversing
        });
    } catch (...) {
        owner.destroy(entity);
        throw;
    }
    return entity;
}

void replace_engines(WorldRegistry& owner, ecs::Entity ship, std::vector<Engine> engines) {
    auto& equipment = owner.get<Propulsion>(ship);
    auto* mounts = owner.try_get<MountedModules>(ship);
    if (!mounts) mounts = &owner.emplace<MountedModules>(ship);
    mounts->children.reserve(mounts->children.size() + engines.size());
    std::vector<ecs::Entity> replacement;
    replacement.reserve(engines.size());
    try {
        for (auto& engine : engines) replacement.push_back(add_engine(owner, ship, std::move(engine)));
    } catch (...) {
        for (const auto entity : replacement) owner.destroy(entity);
        throw;
    }
    equipment.engines.swap(replacement);
    for (auto entity : replacement) std::erase(mounts->children, entity);
    mounts->children.insert(mounts->children.end(), equipment.engines.begin(), equipment.engines.end());
    for (const auto entity : replacement) owner.destroy(entity);
}

} // namespace sim
