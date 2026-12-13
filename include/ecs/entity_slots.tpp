#pragma once

#include <limits>
#include <stdexcept>

namespace ecs {

template <std::uint32_t FirstGeneration, std::uint32_t SlotLimit>
Entity EntitySlots<FirstGeneration, SlotLimit>::create() {
    if (free_head != no_index) {
        const auto index = free_head;
        auto& slot = slots[index];
        free_head = slot.next_free;
        slot.next_free = no_index;
        slot.alive = true;
        return {index, slot.generation};
    }

    if (slots.size() == SlotLimit) {
        throw std::length_error("ECS entity slot limit reached");
    }

    const auto index = static_cast<std::uint32_t>(slots.size());
    slots.emplace_back();
    return {index, FirstGeneration};
}

template <std::uint32_t FirstGeneration, std::uint32_t SlotLimit>
bool EntitySlots<FirstGeneration, SlotLimit>::valid(Entity entity) const noexcept {
    if (entity.index >= slots.size()) {
        return false;
    }
    const auto& slot = slots[entity.index];
    return slot.alive && slot.generation == entity.generation;
}

// Свободные слоты образуют стек. Освобождение и откат не требуют выделения памяти.
template <std::uint32_t FirstGeneration, std::uint32_t SlotLimit>
void EntitySlots<FirstGeneration, SlotLimit>::release(Entity entity) noexcept {
    auto& slot = slots[entity.index];
    slot.alive = false;
    if (slot.generation == std::numeric_limits<std::uint32_t>::max()) {
        return; // При переполнении старый идентификатор мог бы снова стать действительным.
    }

    ++slot.generation;
    slot.next_free = free_head;
    free_head = entity.index;
}

} // namespace ecs
