#pragma once

#include <stdexcept>
#include <utility>

namespace containers {

template <DenseValue T, DenseId Id>
template <class... Args>
DenseStorage<T, Id>::Entry::Entry(Id new_id, Args&&... args)
    : id(new_id), value(std::forward<Args>(args)...) {}

template <DenseValue T, DenseId Id>
Id DenseStorage<T, Id>::add(const T& value) requires std::is_copy_constructible_v<T> {
    return emplace(value);
}

template <DenseValue T, DenseId Id>
Id DenseStorage<T, Id>::add(T&& value) {
    return emplace(std::move_if_noexcept(value));
}

template <DenseValue T, DenseId Id>
template <class... Args>
Id DenseStorage<T, Id>::emplace(Args&&... args) {
    if (entries.size() >= invalid_index || indices.size() > std::numeric_limits<IdValue>::max()) {
        throw std::length_error("DenseStorage: ID or index limit");
    }

    const Id id{static_cast<IdValue>(indices.size())};
    const auto index = static_cast<Index>(entries.size());
    indices.push_back(invalid_index);
    try {
        entries.emplace_back(id, std::forward<Args>(args)...);
    } catch (...) {
        indices.pop_back();
        throw;
    }
    indices.back() = index;
    return id;
}

template <DenseValue T, DenseId Id>
T& DenseStorage<T, Id>::get(Id id) {
    return entries[index_of(id)].value;
}

template <DenseValue T, DenseId Id>
const T& DenseStorage<T, Id>::get(Id id) const {
    return entries[index_of(id)].value;
}

template <DenseValue T, DenseId Id>
T& DenseStorage<T, Id>::at(Index index) {
    return entries.at(index).value;
}

template <DenseValue T, DenseId Id>
const T& DenseStorage<T, Id>::at(Index index) const {
    return entries.at(index).value;
}

template <DenseValue T, DenseId Id>
auto DenseStorage<T, Id>::index_of(Id id) const -> Index {
    if (!contains(id)) {
        throw std::out_of_range("DenseStorage: unknown ID");
    }
    return indices[id.value];
}

template <DenseValue T, DenseId Id>
Id DenseStorage<T, Id>::id_at(Index index) const {
    return entries.at(index).id;
}

template <DenseValue T, DenseId Id>
bool DenseStorage<T, Id>::contains(Id id) const noexcept {
    return id.value < indices.size() && indices[id.value] != invalid_index;
}

template <DenseValue T, DenseId Id>
auto DenseStorage<T, Id>::remove(Id id) -> std::optional<Relocation> {
    const auto index = index_of(id);
    const auto last = static_cast<Index>(entries.size() - 1);
    std::optional<Relocation> moved;
    if (index != last) {
        entries[index] = std::move(entries.back());
        indices[entries[index].id.value] = index;
        moved = Relocation{last, index};
    }
    entries.pop_back();
    indices[id.value] = invalid_index;
    return moved;
}

template <DenseValue T, DenseId Id>
std::size_t DenseStorage<T, Id>::size() const noexcept {
    return entries.size();
}

template <DenseValue T, DenseId Id>
bool DenseStorage<T, Id>::empty() const noexcept {
    return entries.empty();
}

template <DenseValue T, DenseId Id>
void DenseStorage<T, Id>::reserve(std::size_t capacity) {
    if (capacity <= entries.size()) {
        return;
    }
    const auto additional = capacity - entries.size();
    if (capacity > invalid_index || additional > indices.max_size() - indices.size()
        || indices.size() + additional - 1 > std::numeric_limits<IdValue>::max()) {
        throw std::length_error("DenseStorage: reserve exceeds ID or index limit");
    }
    indices.reserve(indices.size() + additional);
    entries.reserve(capacity);
}

template <DenseValue T, DenseId Id>
void DenseStorage<T, Id>::clear() noexcept {
    for (const auto& entry : entries) {
        indices[entry.id.value] = invalid_index;
    }
    entries.clear();
}

} // namespace containers
