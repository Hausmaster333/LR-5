#pragma once

namespace ecs {

template <Component T>
ComponentPool<T>* Registry::find_pool() noexcept {
    return const_cast<ComponentPool<T>*>(std::as_const(*this).find_pool<T>());
}

template <Component T>
const ComponentPool<T>* Registry::find_pool() const noexcept {
    const auto iterator = pools.find(std::type_index{typeid(T)});
    return iterator == pools.end()
        ? nullptr : static_cast<const ComponentPool<T>*>(iterator->second.get());
}

template <Component T, class... Args>
T& Registry::emplace(Entity entity, Args&&... args) {
    const MutationGuard mutation{*this};
    if (!valid(entity)) {
        throw InvalidEntity{};
    }

    const std::type_index type{typeid(T)};
    const auto iterator = pools.find(type);
    if (iterator != pools.end()) {
        auto& pool = static_cast<ComponentPool<T>&>(*iterator->second);
        if (pool.position(entity) != no_index) {
            throw DuplicateComponent{};
        }
        return pool.emplace(entity, std::forward<Args>(args)...);
    }

    // Новый пул становится доступен только после успешной вставки.
    auto pool = std::make_unique<ComponentPool<T>>();
    T& component = pool->emplace(entity, std::forward<Args>(args)...);
    pools.emplace(type, std::move(pool));
    return component;
}

template <Component T>
bool Registry::remove(Entity entity) {
    const MutationGuard mutation{*this};
    if (!valid(entity)) {
        return false;
    }
    auto* pool = find_pool<T>();
    return pool && pool->remove(entity);
}

template <Component T>
bool Registry::has(Entity entity) const noexcept {
    return try_get<T>(entity) != nullptr;
}

template <Component T>
T& Registry::get(Entity entity) {
    return const_cast<T&>(std::as_const(*this).get<T>(entity));
}

template <Component T>
const T& Registry::get(Entity entity) const {
    if (const auto* component = try_get<T>(entity)) {
        return *component;
    }
    if (!valid(entity)) {
        throw InvalidEntity{};
    }
    throw MissingComponent{};
}

template <Component T>
T* Registry::try_get(Entity entity) noexcept {
    return const_cast<T*>(std::as_const(*this).try_get<T>(entity));
}

template <Component T>
const T* Registry::try_get(Entity entity) const noexcept {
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

template <Component... Ts>
    requires (sizeof...(Ts) > 0)
View<false, Ts...> Registry::view() & {
    return View<false, Ts...>{*this};
}

template <Component... Ts>
    requires (sizeof...(Ts) > 0)
View<true, Ts...> Registry::view() const & {
    return View<true, Ts...>{*this};
}

} // namespace ecs
