#pragma once

#include <stdexcept>

namespace ecs {

template <Component T>
template <class... Args>
void StableComponents<T>::emplace_back(Args&&... args) {
    if (count == order.size()) {
        // После отказа при расширении order страница уже может существовать.
        if (count / page_size == pages.size()) {
            pages.push_back(std::make_unique<Slot[]>(page_size));
        }
        order.push_back(&pages.back()[count % page_size]);
    }
    order[count]->emplace(std::forward<Args>(args)...);
    ++count;
}

template <Component T>
void StableComponents<T>::erase(std::size_t index) noexcept {
    order[index]->reset();
    --count;
    std::swap(order[index], order[count]);
}

template <Component T>
T& StableComponents<T>::operator[](std::size_t index) noexcept {
    return **order[index];
}

template <Component T>
const T& StableComponents<T>::operator[](std::size_t index) const noexcept {
    return **order[index];
}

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
        if constexpr (!stable_storage) components[index] = std::move(components.back());
        dense[index] = moved;
        sparse[moved.index] = index;
    }

    dense.pop_back();
    if constexpr (stable_storage) components.erase(index);
    else components.pop_back();
    sparse[entity.index] = no_index;
    return true;
}

template <Component T>
std::unique_ptr<ComponentPoolBase> ComponentPool<T>::snapshot() const {
    if constexpr (requires { typename T::SnapshotStorage; }) {
        auto copy = std::make_unique<ComponentPool<T>>();
        copy->sparse = sparse;
        copy->dense = dense;
        for (std::size_t index = 0; index < dense.size(); ++index) {
            copy->components.emplace_back(component_at(index));
        }
        return copy;
    } else {
        throw std::logic_error("component does not support snapshots");
    }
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
