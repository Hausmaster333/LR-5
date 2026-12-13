#pragma once

#include "ecs/Registry.hpp"

#include <cstddef>
#include <exception>
#include <memory>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace ecs {

enum class CommandKind { create, destroy, emplace, remove };

enum class CommandStatus { applied, invalid_entity, missing_component, duplicate_component, exception };

struct CommandResult {
    CommandKind kind;
    Entity entity;
    CommandStatus status;
    std::exception_ptr exception;
};

class EntityCommandBuffer {
public:
    EntityCommandBuffer() = default;
    EntityCommandBuffer(const EntityCommandBuffer&) = delete;
    EntityCommandBuffer& operator=(const EntityCommandBuffer&) = delete;
    EntityCommandBuffer(EntityCommandBuffer&&) noexcept = default;
    EntityCommandBuffer& operator=(EntityCommandBuffer&&) noexcept = default;

    bool empty() const noexcept {
        return commands_.empty();
    }

    std::size_t size() const noexcept {
        return commands_.size();
    }

    // The full set of component values is owned until this command runs.
    template<class... Ts>
        requires (Component<std::decay_t<Ts>> && ...)
    void create(Ts&&... components) {
        enqueue(CommandKind::create, null_entity,
            [values = std::tuple<std::decay_t<Ts>...>{std::forward<Ts>(components)...}]
            (Registry& registry, CommandResult& result) mutable {
                const Entity entity = registry.create();
                try {
                    const bool added = std::apply([&](auto&... value) {
                        return (attach(registry, entity, std::move(value)) && ...);
                    }, values);
                    if (!added) {
                        registry.destroy(entity);
                        return CommandStatus::duplicate_component;
                    }
                } catch (...) {
                    registry.destroy(entity);
                    throw;
                }

                result.entity = entity;
                return CommandStatus::applied;
            });
    }

    void destroy(Entity entity) {
        enqueue(CommandKind::destroy, entity, [](Registry& registry, CommandResult& result) {
            return registry.destroy(result.entity)
                ? CommandStatus::applied : CommandStatus::invalid_entity;
        });
    }

    // Arguments are retained by value and moved into the constructor at apply time.
    template<Component T, class... Args>
    void emplace(Entity entity, Args&&... args) {
        enqueue(CommandKind::emplace, entity,
            [values = std::tuple<std::decay_t<Args>...>{std::forward<Args>(args)...}]
            (Registry& registry, CommandResult& result) mutable {
                if (!registry.valid(result.entity)) {
                    return CommandStatus::invalid_entity;
                }
                if (registry.has<T>(result.entity)) {
                    return CommandStatus::duplicate_component;
                }

                std::apply([&](auto&&... value) {
                    registry.emplace<T>(result.entity, std::move(value)...);
                }, std::move(values));
                return CommandStatus::applied;
            });
    }

    template<Component T>
    void remove(Entity entity) {
        enqueue(CommandKind::remove, entity, [](Registry& registry, CommandResult& result) {
            if (!registry.valid(result.entity)) {
                return CommandStatus::invalid_entity;
            }
            return registry.remove<T>(result.entity)
                ? CommandStatus::applied : CommandStatus::missing_component;
        });
    }

    // Apply at the phase boundary to the Registry that issued the queued handles.
    // Failure to start leaves the queue intact. Each executed command gets one result.
    [[nodiscard]] std::vector<CommandResult> apply(Registry& registry) {
        registry.require_structural_access();
        std::vector<CommandResult> results;
        results.reserve(commands_.size());
        auto commands = std::exchange(commands_, {});

        for (auto& command : commands) {
            CommandResult result{command->kind, command->entity, CommandStatus::applied, {}};
            try {
                result.status = command->run(registry, result);
            } catch (...) {
                result.status = CommandStatus::exception;
                result.exception = std::current_exception();
            }
            results.push_back(std::move(result));
        }
        return results;
    }

private:
    struct Command {
        Command(CommandKind command_kind, Entity target) : kind(command_kind), entity(target) {}

        CommandKind kind;
        Entity entity;

        virtual ~Command() = default;
        virtual CommandStatus run(Registry& registry, CommandResult& result) = 0;
    };

    template<class Action>
    struct QueuedCommand final : Command {
        QueuedCommand(CommandKind command_kind, Entity target, Action&& action)
            : Command(command_kind, target), action_(std::move(action)) {}

        CommandStatus run(Registry& registry, CommandResult& result) override {
            return action_(registry, result);
        }

    private:
        Action action_;
    };

    template<class Action>
    void enqueue(CommandKind kind, Entity entity, Action&& action) {
        commands_.push_back(std::make_unique<QueuedCommand<Action>>(kind, entity, std::move(action)));
    }

    template<Component T>
    static bool attach(Registry& registry, Entity entity, T&& component) {
        if (registry.has<T>(entity)) {
            return false;
        }
        registry.emplace<T>(entity, std::move(component));
        return true;
    }

    std::vector<std::unique_ptr<Command>> commands_;
};

} // namespace ecs
