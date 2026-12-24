#pragma once

#include "ecs/component_pool.hpp"
#include "ecs/entity_slots.hpp"
#include "ecs/exceptions.hpp"
#include "ecs/view.hpp"

#include <cstddef>
#include <memory>
#include <typeindex>
#include <unordered_map>
#include <utility>

namespace ecs {

class EntityCommandBuffer;

// Реестр обслуживается в одном потоке. Ссылки на компоненты действуют до
// следующего структурного изменения. При T::StableStorage адрес сохраняется
// до удаления самого компонента или уничтожения реестра.
class Registry {
    private:
        friend class EntityCommandBuffer;

        template <bool, Component...>
        friend class View;

        EntitySlots<> entities;
        std::unordered_map<std::type_index, std::unique_ptr<ComponentPoolBase>> pools;
        mutable std::size_t traversals = 0;
        bool mutating = false;

        template <Component T>
        ComponentPool<T>* find_pool() noexcept;

        template <Component T>
        const ComponentPool<T>* find_pool() const noexcept;

        void require_structural_access() const {
            if (traversals != 0 || mutating) throw StructuralMutationError{};
        }

    public:
        Registry() = default;
        Registry(const Registry&) = delete;
        Registry(Registry&&) = delete;
        Registry& operator=(const Registry&) = delete;
        Registry& operator=(Registry&&) = delete;

        // Снимок сохраняет handles внутри копии, включая поколения свободных слотов.
        std::unique_ptr<Registry> snapshot() const {
            const TraversalGuard traversal{*this};
            auto copy = std::make_unique<Registry>();
            copy->entities = entities;
            copy->pools.reserve(pools.size());
            for (const auto& [type, pool] : pools) {
                if (pool->size() == 0) continue;
                copy->pools.emplace(type, pool->snapshot());
            }
            return copy;
        }

        Entity create() {
            const MutationGuard mutation{*this};
            return entities.create();
        }

        bool valid(Entity entity) const noexcept {
            return entities.valid(entity);
        }

        bool destroy(Entity entity) {
            const MutationGuard mutation{*this};
            if (!valid(entity)) return false;

            for (auto& entry : pools) {
                entry.second->remove(entity);
            }
            entities.release(entity);
            return true;
        }

        template <Component T, class... Args>
        T& emplace(Entity entity, Args&&... args);

        template <Component T>
        bool remove(Entity entity);

        template <Component T>
        bool has(Entity entity) const noexcept;

        template <Component T>
        T& get(Entity entity);

        template <Component T>
        const T& get(Entity entity) const;

        template <Component T>
        T* try_get(Entity entity) noexcept;

        template <Component T>
        const T* try_get(Entity entity) const noexcept;

        template <Component... Ts>
            requires (sizeof...(Ts) > 0)
        View<false, Ts...> view() &;

        template <Component... Ts>
            requires (sizeof...(Ts) > 0)
        View<true, Ts...> view() const &;

        template <Component... Ts>
        auto view() const && = delete;

    private:
        // Запрещает повторный вход из конструктора компонента.
        class MutationGuard {
            private:
                Registry& registry;

            public:
                explicit MutationGuard(Registry& owner) : registry(owner) {
                    registry.require_structural_access();
                    registry.mutating = true;
                }

                MutationGuard(const MutationGuard&) = delete;
                MutationGuard& operator=(const MutationGuard&) = delete;

                ~MutationGuard() { registry.mutating = false; }
        };

        // Каждая живая копия итератора удерживает запрет структурных изменений.
        class TraversalGuard {
            private:
                const Registry* registry = nullptr;

            public:
                TraversalGuard() = default;

                explicit TraversalGuard(const Registry& owner) : registry(&owner) {
                    if (registry->mutating) throw StructuralMutationError{};
                    ++registry->traversals;
                }

                TraversalGuard(const TraversalGuard& other) noexcept : registry(other.registry) {
                    if (registry) ++registry->traversals;
                }

                TraversalGuard(TraversalGuard&& other) noexcept
                    : registry(std::exchange(other.registry, nullptr)) {}

                TraversalGuard& operator=(TraversalGuard other) noexcept {
                    std::swap(registry, other.registry);
                    return *this;
                }

                ~TraversalGuard() {
                    if (registry) --registry->traversals;
                }

                explicit operator bool() const noexcept { return registry != nullptr; }
        };
};

} // namespace ecs

#include "ecs/registry.tpp"
