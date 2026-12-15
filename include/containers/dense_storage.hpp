#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <type_traits>
#include <vector>

namespace containers {

// Удаление заполняет свободную позицию последней записью без исключений.
template <class T>
concept DenseValue = std::is_object_v<T>
    && std::same_as<T, std::remove_cv_t<T>>
    && std::is_nothrow_move_assignable_v<T>
    && std::is_nothrow_destructible_v<T>
    && (std::is_nothrow_move_constructible_v<T> || std::is_copy_constructible_v<T>);

template <class Id>
concept DenseId = std::unsigned_integral<decltype(Id::value)>
    && !std::same_as<decltype(Id::value), bool>
    && std::is_nothrow_copy_constructible_v<Id>
    && std::is_nothrow_copy_assignable_v<Id>
    && std::is_nothrow_move_constructible_v<Id>
    && std::is_nothrow_move_assignable_v<Id>
    && std::is_nothrow_destructible_v<Id>
    && requires (decltype(Id::value) value) {
        { Id{value} } noexcept -> std::same_as<Id>;
    };

template <DenseValue T, DenseId Id>
class DenseStorage {
    public:
        using Index = std::uint32_t;

        struct Relocation {
            Index from;
            Index to;
        };

    private:
        using IdValue = decltype(Id::value);
        static constexpr auto invalid_index = std::numeric_limits<Index>::max();

        struct Entry {
            Id id;
            T value;

            template <class... Args>
            explicit Entry(Id new_id, Args&&... args);
        };

        std::vector<Entry> entries;
        std::vector<Index> indices;

    public:
        DenseStorage() = default;
        DenseStorage(const DenseStorage&) = delete;
        DenseStorage& operator=(const DenseStorage&) = delete;
        DenseStorage(DenseStorage&&) = delete;
        DenseStorage& operator=(DenseStorage&&) = delete;

        Id add(const T& value) requires std::is_copy_constructible_v<T>;
        Id add(T&& value);
        template <class... Args>
        Id emplace(Args&&... args);

        T& get(Id id);
        const T& get(Id id) const;
        T& at(Index index);
        const T& at(Index index) const;
        Index index_of(Id id) const;
        Id id_at(Index index) const;
        bool contains(Id id) const noexcept;

        std::optional<Relocation> remove(Id id);
        std::size_t size() const noexcept;
        bool empty() const noexcept;
        void reserve(std::size_t capacity);
        void clear() noexcept;
};

} // namespace containers

#include "containers/dense_storage.tpp"
