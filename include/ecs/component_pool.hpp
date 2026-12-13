#pragma once

#include "ecs/entity.hpp"

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>
#include <vector>

namespace ecs {

// Удаление заполняет освободившееся место последним элементом пула.
// Перемещение и уничтожение компонента должны проходить без исключений.
template <class T>
concept Component = std::is_object_v<T>
    && !std::is_array_v<T>
    && std::same_as<T, std::remove_cv_t<T>>
    && std::is_nothrow_move_constructible_v<T>
    && std::is_nothrow_move_assignable_v<T>
    && std::is_nothrow_destructible_v<T>;

class ComponentPoolBase {
    protected:
        std::vector<std::uint32_t> sparse; // Индекс сущности → позиция в dense
        std::vector<Entity> dense;         // Позиция компонента → сущность

    public:
        virtual ~ComponentPoolBase() = default;
        virtual bool remove(Entity entity) noexcept = 0;

        std::size_t size() const noexcept { return dense.size(); }
        Entity entity_at(std::size_t index) const noexcept { return dense[index]; }

        std::uint32_t position(Entity entity) const noexcept {
            if (entity.index >= sparse.size()) return no_index;

            const auto index = sparse[entity.index];
            return index < dense.size() && dense[index] == entity ? index : no_index;
        }
};

template <Component T>
class ComponentPool final : public ComponentPoolBase {
    private:
        // Обёртка сохраняет обычные bool& и bool* вместо прокси std::vector<bool>.
        struct StoredBool {
            bool value;

            template <class... Args>
            explicit StoredBool(Args&&... args) : value(std::forward<Args>(args)...) {}
        };

        using Stored = std::conditional_t<std::same_as<T, bool>, StoredBool, T>;
        std::vector<Stored> components;

    public:
        template <class... Args>
        T& emplace(Entity entity, Args&&... args);

        bool remove(Entity entity) noexcept override;
        T& component_at(std::size_t index) noexcept;
        const T& component_at(std::size_t index) const noexcept;
};

} // namespace ecs

#include "ecs/component_pool.tpp"
