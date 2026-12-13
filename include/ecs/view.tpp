#pragma once

namespace ecs {

template <bool IsConst, Component... Ts>
View<IsConst, Ts...>::View(RegistryType& owner) noexcept : registry(&owner) {}

template <bool IsConst, Component... Ts>
auto View<IsConst, Ts...>::find_pools(RegistryType& owner) noexcept -> Pools {
    return {owner.template find_pool<Ts>()...};
}

template <bool IsConst, Component... Ts>
auto View<IsConst, Ts...>::pool_addresses(const Pools& pools) noexcept -> PoolAddresses {
    return std::apply([](const auto*... pool) {
        return PoolAddresses{pool...};
    }, pools);
}

template <bool IsConst, Component... Ts>
const ComponentPoolBase* View<IsConst, Ts...>::smallest_pool(const PoolAddresses& pools) noexcept {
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

template <bool IsConst, Component... Ts>
auto View<IsConst, Ts...>::begin() const -> Iterator {
    return Iterator{*registry};
}

template <bool IsConst, Component... Ts>
std::default_sentinel_t View<IsConst, Ts...>::end() const noexcept {
    return {};
}

template <bool IsConst, Component... Ts>
std::size_t View<IsConst, Ts...>::size_hint() const {
    const typename RegistryType::Traversal traversal{*registry};
    const auto* pool = smallest_pool(pool_addresses(find_pools(*registry)));
    return pool ? pool->size() : 0;
}

template <bool IsConst, Component... Ts>
View<IsConst, Ts...>::Iterator::Iterator(RegistryType& owner)
    : traversal(owner),
      pools(find_pools(owner)),
      addresses(pool_addresses(pools)),
      driver(smallest_pool(addresses)) {
    advance_to_match();
}

template <bool IsConst, Component... Ts>
auto View<IsConst, Ts...>::Iterator::operator*() const noexcept -> value_type {
    return row(Columns{});
}

template <bool IsConst, Component... Ts>
template <std::size_t... Indices>
auto View<IsConst, Ts...>::Iterator::row(std::index_sequence<Indices...>) const noexcept -> value_type {
    return {driver->entity_at(offset),
            std::get<Indices>(pools)->component_at(positions[Indices])...};
}

template <bool IsConst, Component... Ts>
auto View<IsConst, Ts...>::Iterator::operator++() noexcept -> Iterator& {
    ++offset;
    advance_to_match();
    return *this;
}

template <bool IsConst, Component... Ts>
auto View<IsConst, Ts...>::Iterator::operator++(int) noexcept -> Iterator {
    auto previous = *this;
    ++*this;
    return previous;
}

template <bool IsConst, Component... Ts>
bool View<IsConst, Ts...>::Iterator::operator==(const Iterator& other) const noexcept {
    if (!traversal) {
        return !other.traversal;
    }
    return other.traversal && driver == other.driver && offset == other.offset;
}

template <bool IsConst, Component... Ts>
bool View<IsConst, Ts...>::Iterator::operator==(std::default_sentinel_t) const noexcept {
    return !traversal;
}

// Запоминаем найденные позиции, чтобы при разыменовании не искать их повторно.
template <bool IsConst, Component... Ts>
bool View<IsConst, Ts...>::Iterator::matches(Entity entity) noexcept {
    for (std::size_t column = 0; column < addresses.size(); ++column) {
        const auto* pool = addresses[column];
        auto& position = positions[column];
        position = pool == driver
            ? static_cast<std::uint32_t>(offset) : pool->position(entity);
        if (position == no_index) {
            return false;
        }
    }
    return true;
}

template <bool IsConst, Component... Ts>
void View<IsConst, Ts...>::Iterator::advance_to_match() noexcept {
    if (driver) {
        for (; offset < driver->size(); ++offset) {
            if (matches(driver->entity_at(offset))) {
                return;
            }
        }
    }
    driver = nullptr;
    traversal = {}; // Последний исчерпанный итератор разрешает структурные изменения.
}

} // namespace ecs
