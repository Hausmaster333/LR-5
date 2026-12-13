#pragma once

namespace ecs {

template <Component T>
template <class... Args>
T& ComponentPool<T>::emplace(Entity entity, Args&&... args) {
    if (entity.index >= sparse.size()) {
        sparse.resize(static_cast<std::size_t>(entity.index) + 1, no_index);
    }

    const auto index = static_cast<std::uint32_t>(dense.size());
    dense.push_back(entity);
    try {
        components.emplace_back(std::forward<Args>(args)...);
    } catch (...) {
        dense.pop_back();
        throw;
    }

    // Публикуем индекс только после успешной вставки в оба массива.
    sparse[entity.index] = index;
    return component_at(index);
}

template <Component T>
bool ComponentPool<T>::remove(Entity entity) noexcept {
    const auto index = position(entity);
    if (index == no_index) {
        return false;
    }

    if (index != dense.size() - 1) {
        const auto moved = dense.back();
        components[index] = std::move(components.back());
        dense[index] = moved;
        sparse[moved.index] = index;
    }

    dense.pop_back();
    components.pop_back();
    sparse[entity.index] = no_index;
    return true;
}

template <Component T>
T& ComponentPool<T>::component_at(std::size_t index) noexcept {
    if constexpr (std::same_as<T, bool>) {
        return components[index].value;
    } else {
        return components[index];
    }
}

template <Component T>
const T& ComponentPool<T>::component_at(std::size_t index) const noexcept {
    if constexpr (std::same_as<T, bool>) {
        return components[index].value;
    } else {
        return components[index];
    }
}

} // namespace ecs
