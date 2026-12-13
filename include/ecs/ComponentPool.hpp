#pragma once

#include "ecs/Entity.hpp"

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

namespace ecs {

// Dense storage can relocate components, and removing one must not throw.
template<class T>
concept Component = std::is_object_v<T>
    && !std::is_array_v<T>
    && std::same_as<T, std::remove_cv_t<T>>
    && std::is_nothrow_move_constructible_v<T>
    && std::is_nothrow_move_assignable_v<T>
    && std::is_nothrow_destructible_v<T>;

class ComponentPoolBase {
public:
    virtual ~ComponentPoolBase() = default;
    virtual bool remove(Entity entity) noexcept = 0;

    std::uint32_t position(Entity entity) const noexcept {
        if (entity.index >= sparse_.size()) {
            return no_index;
        }
        const auto index = sparse_[entity.index];
        return index < dense_.size() && dense_[index] == entity ? index : no_index;
    }

    std::size_t size() const noexcept {
        return dense_.size();
    }

    Entity entity_at(std::size_t index) const noexcept {
        return dense_[index];
    }

protected:
    std::vector<std::uint32_t> sparse_;
    std::vector<Entity> dense_;
};

template<Component T>
class ComponentPool final : public ComponentPoolBase {
    // A bool component still exposes a real reference and pointer.
    struct StoredBool {
        template<class... Args>
        explicit StoredBool(Args&&... args) : value(std::forward<Args>(args)...) {}

        bool value;
    };

    using Stored = std::conditional_t<std::same_as<T, bool>, StoredBool, T>;

public:
    template<class... Args>
    T& emplace(Entity entity, Args&&... args) {
        if (entity.index >= sparse_.size()) {
            sparse_.resize(static_cast<std::size_t>(entity.index) + 1, no_index);
        }

        const auto index = static_cast<std::uint32_t>(dense_.size());
        dense_.push_back(entity);
        try {
            components_.emplace_back(std::forward<Args>(args)...);
        } catch (...) {
            dense_.pop_back();
            throw;
        }

        sparse_[entity.index] = index;
        return component_at(index);
    }

    bool remove(Entity entity) noexcept override {
        const auto index = position(entity);
        if (index == no_index) {
            return false;
        }

        if (index != dense_.size() - 1) {
            const auto moved = dense_.back();
            components_[index] = std::move(components_.back());
            dense_[index] = moved;
            sparse_[moved.index] = index;
        }

        dense_.pop_back();
        components_.pop_back();
        sparse_[entity.index] = no_index;
        return true;
    }

    T& component_at(std::size_t index) noexcept {
        if constexpr (std::same_as<T, bool>) {
            return components_[index].value;
        } else {
            return components_[index];
        }
    }

    const T& component_at(std::size_t index) const noexcept {
        if constexpr (std::same_as<T, bool>) {
            return components_[index].value;
        } else {
            return components_[index];
        }
    }

private:
    std::vector<Stored> components_;
};

} // namespace ecs
