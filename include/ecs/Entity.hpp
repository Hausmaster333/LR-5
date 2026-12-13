#pragma once

#include <compare>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace ecs {

// A runtime handle belongs to the Registry that issued it.
struct Entity {
    std::uint32_t index{};
    std::uint32_t generation{};

    constexpr auto operator<=>(const Entity&) const = default;
};

inline constexpr Entity null_entity{};

inline constexpr auto no_index = std::numeric_limits<std::uint32_t>::max();

// Alternative bounds let tests exercise the production retirement and exhaustion paths.
template<std::uint32_t FirstGeneration = 1, std::uint32_t SlotLimit = no_index>
class EntitySlots {
    static_assert(FirstGeneration > 0);

public:
    Entity create() {
        if (free_head_ != no_index) {
            const auto index = free_head_;
            auto& slot = slots_[index];
            free_head_ = slot.next_free;
            slot.next_free = no_index;
            slot.alive = true;
            return {index, slot.generation};
        }

        if (slots_.size() == SlotLimit) {
            throw std::length_error("ECS entity slot limit reached");
        }

        const auto index = static_cast<std::uint32_t>(slots_.size());
        slots_.emplace_back();
        return {index, FirstGeneration};
    }

    bool valid(Entity entity) const noexcept {
        if (entity.index >= slots_.size()) {
            return false;
        }
        const auto& slot = slots_[entity.index];
        return slot.alive && slot.generation == entity.generation;
    }

    // The free stack is stored in the slots so release and rollback cannot allocate.
    // The caller has already checked the complete handle.
    void release(Entity entity) noexcept {
        auto& slot = slots_[entity.index];
        slot.alive = false;
        if (slot.generation == std::numeric_limits<std::uint32_t>::max()) {
            return;
        }

        ++slot.generation;
        slot.next_free = free_head_;
        free_head_ = entity.index;
    }

private:
    struct Slot {
        std::uint32_t generation{FirstGeneration};
        std::uint32_t next_free{no_index};
        bool alive{true};
    };

    std::vector<Slot> slots_;
    std::uint32_t free_head_{no_index};
};

} // namespace ecs
