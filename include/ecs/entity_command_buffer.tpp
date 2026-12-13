#pragma once

#include <tuple>

namespace ecs {

template <class Action>
EntityCommandBuffer::QueuedCommand<Action>::QueuedCommand(CommandKind command_kind, Entity target,
                                                          Action&& operation)
    : Command(command_kind, target), action(std::move(operation)) {}

template <class Action>
CommandStatus EntityCommandBuffer::QueuedCommand<Action>::run(Registry& registry, Entity& target) {
    return action(registry, target);
}

template <class Action>
void EntityCommandBuffer::enqueue(CommandKind kind, Entity entity, Action&& action) {
    commands.push_back(std::make_unique<QueuedCommand<Action>>(kind, entity, std::move(action)));
}

template <Component T>
bool EntityCommandBuffer::attach(Registry& registry, Entity entity, T&& component) {
    if (registry.has<T>(entity)) {
        return false;
    }
    registry.emplace<T>(entity, std::move(component));
    return true;
}

// При неудаче снимаем весь комплект, включая уже добавленные компоненты.
template <class... Ts>
    requires (Component<std::decay_t<Ts>> && ...)
void EntityCommandBuffer::create(Ts&&... components) {
    enqueue(CommandKind::Create, null_entity,
        [values = std::tuple<std::decay_t<Ts>...>{std::forward<Ts>(components)...}]
        (Registry& registry, Entity& target) mutable {
            const Entity entity = registry.create();
            try {
                const bool added = std::apply([&](auto&... value) {
                    return (attach(registry, entity, std::move(value)) && ...);
                }, values);
                if (!added) {
                    registry.destroy(entity);
                    return CommandStatus::DuplicateComponent;
                }
            } catch (...) {
                registry.destroy(entity);
                throw;
            }

            target = entity;
            return CommandStatus::Applied;
        });
}

template <Component T, class... Args>
void EntityCommandBuffer::emplace(Entity entity, Args&&... args) {
    enqueue(CommandKind::Emplace, entity,
        [values = std::tuple<std::decay_t<Args>...>{std::forward<Args>(args)...}]
        (Registry& registry, Entity target) mutable {
            if (!registry.valid(target)) {
                return CommandStatus::InvalidEntity;
            }
            if (registry.has<T>(target)) {
                return CommandStatus::DuplicateComponent;
            }

            std::apply([&](auto&&... value) {
                registry.emplace<T>(target, std::move(value)...);
            }, std::move(values));
            return CommandStatus::Applied;
        });
}

template <Component T>
void EntityCommandBuffer::remove(Entity entity) {
    enqueue(CommandKind::Remove, entity, [](Registry& registry, Entity target) {
        if (!registry.valid(target)) {
            return CommandStatus::InvalidEntity;
        }
        return registry.remove<T>(target)
            ? CommandStatus::Applied : CommandStatus::MissingComponent;
    });
}

} // namespace ecs
