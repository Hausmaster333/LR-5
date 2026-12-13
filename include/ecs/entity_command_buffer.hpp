#pragma once

#include "ecs/registry.hpp"

#include <cstddef>
#include <exception>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace ecs {

enum class CommandKind {
    Create,
    Destroy,
    Emplace,
    Remove
};

enum class CommandStatus {
    Applied,
    InvalidEntity,      // Сущность уже удалена или идентификатор устарел
    MissingComponent,   // Удаляемого компонента нет
    DuplicateComponent, // Компонент этого типа уже существует
    Exception           // Исходное исключение сохранено в результате
};

struct CommandResult {
    CommandKind kind;
    Entity entity; // Для Create возвращается новый идентификатор или null_entity при отказе
    CommandStatus status;
    std::exception_ptr exception;

    CommandResult(CommandKind operation, Entity target, CommandStatus outcome)
        : kind(operation), entity(target), status(outcome) {
        if (status == CommandStatus::Exception) {
            throw std::invalid_argument("Exception status requires an exception");
        }
        if (status == CommandStatus::Applied && entity == null_entity) {
            throw std::invalid_argument("An applied command requires an entity");
        }
    }

    CommandResult(CommandKind operation, Entity target, std::exception_ptr error)
        : kind(operation), entity(target), status(CommandStatus::Exception), exception(std::move(error)) {
        if (!exception) throw std::invalid_argument("Empty command exception");
    }

    bool is_applied() const noexcept { return status == CommandStatus::Applied; }
    bool has_exception() const noexcept { return exception != nullptr; }

    // Обычный отказ команды возвращается через status и не прерывает обработку.
    void rethrow_exception() const {
        if (exception) std::rethrow_exception(exception);
    }
};

class EntityCommandBuffer {
    private:
        struct Command {
            CommandKind kind;
            Entity entity;

            Command(CommandKind command_kind, Entity target) : kind(command_kind), entity(target) {}
            virtual ~Command() = default;

            virtual CommandStatus run(Registry& registry, Entity& target) = 0;
        };

        template <class Action>
        class QueuedCommand final : public Command {
            private:
                Action action;

            public:
                QueuedCommand(CommandKind command_kind, Entity target, Action&& operation);
                CommandStatus run(Registry& registry, Entity& target) override;
        };

        std::vector<std::unique_ptr<Command>> commands;

        template <class Action>
        void enqueue(CommandKind kind, Entity entity, Action&& action);

        template <Component T>
        static bool attach(Registry& registry, Entity entity, T&& component);

    public:
        EntityCommandBuffer() = default;
        EntityCommandBuffer(const EntityCommandBuffer&) = delete;
        EntityCommandBuffer(EntityCommandBuffer&&) noexcept = default;
        EntityCommandBuffer& operator=(const EntityCommandBuffer&) = delete;
        EntityCommandBuffer& operator=(EntityCommandBuffer&&) noexcept = default;

        bool empty() const noexcept { return commands.empty(); }
        std::size_t size() const noexcept { return commands.size(); }

        // Буфер владеет комплектом компонентов до применения команды.
        template <class... Ts>
            requires (Component<std::decay_t<Ts>> && ...)
        void create(Ts&&... components);

        void destroy(Entity entity) {
            enqueue(CommandKind::Destroy, entity, [](Registry& registry, Entity target) {
                return registry.destroy(target)
                    ? CommandStatus::Applied : CommandStatus::InvalidEntity;
            });
        }

        // Аргументы сохраняются по значению. Конструктор T вызывается в apply.
        template <Component T, class... Args>
        void emplace(Entity entity, Args&&... args);

        template <Component T>
        void remove(Entity entity);

        // До начала выполнения очередь сохраняется при сбое. После начала каждая
        // команда получает свой результат, даже если предыдущая завершилась ошибкой.
        [[nodiscard]] std::vector<CommandResult> apply(Registry& registry) {
            registry.require_structural_access();
            std::vector<CommandResult> results;
            results.reserve(commands.size());
            auto pending = std::exchange(commands, {});

            for (auto& command : pending) {
                // Только Create заменяет пустой идентификатор после сборки всех компонентов.
                Entity target = command->entity;
                try {
                    const auto status = command->run(registry, target);
                    results.emplace_back(command->kind, target, status);
                } catch (...) {
                    results.emplace_back(command->kind, target, std::current_exception());
                }
            }
            return results;
        }
};

} // namespace ecs

#include "ecs/entity_command_buffer.tpp"
