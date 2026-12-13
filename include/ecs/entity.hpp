#pragma once

#include <compare>
#include <cstdint>
#include <limits>

namespace ecs {

// Идентификатор действует только в том реестре, который его выдал.
struct Entity {
    std::uint32_t index{};
    std::uint32_t generation{};

    constexpr auto operator<=>(const Entity&) const = default;
};

inline constexpr Entity null_entity{};
inline constexpr auto no_index = std::numeric_limits<std::uint32_t>::max();

} // namespace ecs
