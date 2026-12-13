#pragma once

#include "ecs/ComponentPool.hpp"
#include "ecs/Entity.hpp"

#include <array>
#include <cstddef>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <tuple>
#include <type_traits>
#include <typeindex>
#include <unordered_map>
#include <utility>

namespace ecs {

class InvalidEntity : public std::out_of_range {
public:
    InvalidEntity() : std::out_of_range("ECS entity is invalid") {}
};

class MissingComponent : public std::out_of_range {
public:
    MissingComponent() : std::out_of_range("ECS component is missing") {}
};

class DuplicateComponent : public std::logic_error {
public:
    DuplicateComponent() : std::logic_error("ECS component already exists") {}
};

class StructuralMutationError : public std::logic_error {
public:
    StructuralMutationError()
        : std::logic_error("ECS traversal and structural mutation cannot overlap") {}
};

class EntityCommandBuffer;

template<bool IsConst, Component... Ts>
class View;

// The Registry and its ranges are used on one thread. Components and iterators
// must stay within the phase in which they were obtained.
class Registry {
public:
    Registry() = default;
    Registry(const Registry&) = delete;
    Registry& operator=(const Registry&) = delete;
    Registry(Registry&&) = delete;
    Registry& operator=(Registry&&) = delete;

    Entity create() {
        const Mutation mutation{*this};
        return entities_.create();
    }

    bool destroy(Entity entity) {
        const Mutation mutation{*this};
        if (!valid(entity)) {
            return false;
        }

        for (auto& entry : pools_) {
            entry.second->remove(entity);
        }
        entities_.release(entity);
        return true;
    }

    bool valid(Entity entity) const noexcept {
        return entities_.valid(entity);
    }

    template<Component T, class... Args>
    T& emplace(Entity entity, Args&&... args) {
        const Mutation mutation{*this};
        if (!valid(entity)) {
            throw InvalidEntity{};
        }

        const std::type_index type{typeid(T)};
        const auto iterator = pools_.find(type);
        if (iterator != pools_.end()) {
            auto& pool = static_cast<ComponentPool<T>&>(*iterator->second);
            if (pool.position(entity) != no_index) {
                throw DuplicateComponent{};
            }
            return pool.emplace(entity, std::forward<Args>(args)...);
        }

        auto pool = std::make_unique<ComponentPool<T>>();
        T& component = pool->emplace(entity, std::forward<Args>(args)...);
        pools_.emplace(type, std::move(pool));
        return component;
    }

    template<Component T>
    bool remove(Entity entity) {
        const Mutation mutation{*this};
        if (!valid(entity)) {
            return false;
        }
        auto* pool = find_pool<T>();
        return pool && pool->remove(entity);
    }

    template<Component T>
    bool has(Entity entity) const noexcept {
        return try_get<T>(entity) != nullptr;
    }

    template<Component T>
    T& get(Entity entity) {
        return const_cast<T&>(std::as_const(*this).get<T>(entity));
    }

    template<Component T>
    const T& get(Entity entity) const {
        if (const auto* component = try_get<T>(entity)) {
            return *component;
        }
        if (!valid(entity)) {
            throw InvalidEntity{};
        }
        throw MissingComponent{};
    }

    template<Component T>
    T* try_get(Entity entity) noexcept {
        return const_cast<T*>(std::as_const(*this).try_get<T>(entity));
    }

    template<Component T>
    const T* try_get(Entity entity) const noexcept {
        if (!valid(entity)) {
            return nullptr;
        }

        const auto* pool = find_pool<T>();
        if (pool) {
            const auto index = pool->position(entity);
            if (index != no_index) {
                return std::addressof(pool->component_at(index));
            }
        }
        return nullptr;
    }

    template<Component... Ts>
        requires (sizeof...(Ts) > 0)
    auto view() &;

    template<Component... Ts>
        requires (sizeof...(Ts) > 0)
    auto view() const &;

    template<Component... Ts>
    auto view() const && = delete;

private:
    friend class EntityCommandBuffer;
    template<bool, Component...>
    friend class View;

    template<Component T>
    ComponentPool<T>* find_pool() noexcept {
        return const_cast<ComponentPool<T>*>(std::as_const(*this).find_pool<T>());
    }

    template<Component T>
    const ComponentPool<T>* find_pool() const noexcept {
        const auto iterator = pools_.find(std::type_index{typeid(T)});
        return iterator == pools_.end()
            ? nullptr : static_cast<const ComponentPool<T>*>(iterator->second.get());
    }

    void require_structural_access() const {
        if (traversals_ != 0 || mutating_) {
            throw StructuralMutationError{};
        }
    }

    class Mutation {
    public:
        explicit Mutation(Registry& registry) : registry_(registry) {
            registry_.require_structural_access();
            registry_.mutating_ = true;
        }

        Mutation(const Mutation&) = delete;
        Mutation& operator=(const Mutation&) = delete;

        ~Mutation() {
            registry_.mutating_ = false;
        }

    private:
        Registry& registry_;
    };

    class Traversal {
    public:
        Traversal() = default;

        explicit Traversal(const Registry& registry) : registry_(&registry) {
            if (registry_->mutating_) {
                throw StructuralMutationError{};
            }
            ++registry_->traversals_;
        }

        Traversal(const Traversal& other) noexcept : registry_(other.registry_) {
            if (registry_) {
                ++registry_->traversals_;
            }
        }

        Traversal(Traversal&& other) noexcept
            : registry_(std::exchange(other.registry_, nullptr)) {}

        Traversal& operator=(Traversal other) noexcept {
            std::swap(registry_, other.registry_);
            return *this;
        }

        explicit operator bool() const noexcept {
            return registry_ != nullptr;
        }

        ~Traversal() {
            if (registry_) {
                --registry_->traversals_;
            }
        }

    private:
        const Registry* registry_{};
    };

    EntitySlots<> entities_;
    std::unordered_map<std::type_index, std::unique_ptr<ComponentPoolBase>> pools_;
    mutable std::size_t traversals_{};
    bool mutating_{};
};

template<bool IsConst, Component... Ts>
class View {
    using RegistryType = std::conditional_t<IsConst, const Registry, Registry>;

    template<class T>
    using MaybeConst = std::conditional_t<IsConst, const T, T>;

    using Pools = std::tuple<MaybeConst<ComponentPool<Ts>>*...>;
    using PoolAddresses = std::array<const ComponentPoolBase*, sizeof...(Ts)>;
    using Columns = std::index_sequence_for<Ts...>;

public:
    class Iterator {
    public:
        using iterator_concept = std::forward_iterator_tag;
        using value_type = std::tuple<Entity, MaybeConst<Ts>&...>;
        using difference_type = std::ptrdiff_t;

        Iterator() = default;

        value_type operator*() const noexcept {
            return row(Columns{});
        }

        Iterator& operator++() noexcept {
            ++offset_;
            advance_to_match();
            return *this;
        }

        Iterator operator++(int) noexcept {
            auto previous = *this;
            ++*this;
            return previous;
        }

        bool operator==(const Iterator& other) const noexcept {
            if (!traversal_) {
                return !other.traversal_;
            }
            return other.traversal_ && driver_ == other.driver_ && offset_ == other.offset_;
        }

        bool operator==(std::default_sentinel_t) const noexcept {
            return !traversal_;
        }

    private:
        friend class View;

        explicit Iterator(RegistryType& registry)
            : traversal_(registry),
              pools_(find_pools(registry)),
              addresses_(pool_addresses(pools_)),
              driver_(smallest_pool(addresses_)) {
            advance_to_match();
        }

        template<std::size_t... Indices>
        value_type row(std::index_sequence<Indices...>) const noexcept {
            return {driver_->entity_at(offset_),
                std::get<Indices>(pools_)->component_at(positions_[Indices])...};
        }

        bool matches(Entity entity) noexcept {
            for (std::size_t column = 0; column < addresses_.size(); ++column) {
                const auto* pool = addresses_[column];
                auto& position = positions_[column];
                position = pool == driver_
                    ? static_cast<std::uint32_t>(offset_) : pool->position(entity);
                if (position == no_index) {
                    return false;
                }
            }
            return true;
        }

        void advance_to_match() noexcept {
            if (driver_) {
                for (; offset_ < driver_->size(); ++offset_) {
                    if (matches(driver_->entity_at(offset_))) {
                        return;
                    }
                }
            }
            driver_ = nullptr;
            traversal_ = {};
        }

        Registry::Traversal traversal_;
        Pools pools_{};
        PoolAddresses addresses_{};
        const ComponentPoolBase* driver_{};
        std::size_t offset_{};
        std::array<std::uint32_t, sizeof...(Ts)> positions_{};
    };

    Iterator begin() const {
        return Iterator{*registry_};
    }

    std::default_sentinel_t end() const noexcept {
        return {};
    }

    // The number of candidates before the remaining component predicates.
    std::size_t size_hint() const {
        const Registry::Traversal traversal{*registry_};
        const auto* pool = smallest_pool(pool_addresses(find_pools(*registry_)));
        return pool ? pool->size() : 0;
    }

private:
    friend class Registry;

    explicit View(RegistryType& registry) noexcept : registry_(&registry) {}

    static Pools find_pools(RegistryType& registry) noexcept {
        return {registry.template find_pool<Ts>()...};
    }

    static PoolAddresses pool_addresses(const Pools& pools) noexcept {
        return std::apply([](const auto*... pool) {
            return PoolAddresses{pool...};
        }, pools);
    }

    static const ComponentPoolBase* smallest_pool(const PoolAddresses& pools) noexcept {
        const ComponentPoolBase* smallest = nullptr;
        for (const auto* pool : pools) {
            if (!pool || pool->size() == 0) {
                return nullptr;
            }
            if (!smallest || pool->size() < smallest->size()) {
                smallest = pool;
            }
        }
        return smallest;
    }

    RegistryType* registry_;
};

template<Component... Ts>
    requires (sizeof...(Ts) > 0)
auto Registry::view() & {
    return View<false, Ts...>{*this};
}

template<Component... Ts>
    requires (sizeof...(Ts) > 0)
auto Registry::view() const & {
    return View<true, Ts...>{*this};
}

} // namespace ecs
