#pragma once

#include "ecs/entity.hpp"

#include <cstdint>
#include <vector>

namespace ecs {

// Параметры позволяют проверить переполнение поколения и исчерпание слотов.
template <std::uint32_t FirstGeneration = 1, std::uint32_t SlotLimit = no_index>
class EntitySlots {
    private:
        static_assert(FirstGeneration > 0);

        struct Slot {
            std::uint32_t generation = FirstGeneration;
            std::uint32_t next_free = no_index;
            bool alive = true;
        };

        std::vector<Slot> slots;
        std::uint32_t free_head = no_index;

    public:
        Entity create();
        bool valid(Entity entity) const noexcept;

        // Вызывается после проверки индекса и поколения.
        void release(Entity entity) noexcept;
};

} // namespace ecs

#include "ecs/entity_slots.tpp"
