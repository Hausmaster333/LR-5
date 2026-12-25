#pragma once

#include "sim/physics/vec2.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace sim {

enum class Mineral {
    Ore,
    Ice
};

struct Deposit {
    std::uint32_t system{};
    std::uint32_t parent{};
    std::optional<std::size_t> region;
    Vec2 local_position;
    Mineral mineral{};
    std::uint64_t remaining{};
    double difficulty{};
    std::uint64_t reserved{};

    std::uint64_t available() const noexcept { return remaining - reserved; }
    Vec2 offset_at(double parent_mass, double time) const;

    // Детализация наблюдения не создаёт независимых запасов.
    std::uint64_t sector_stock(std::size_t sector, std::size_t count) const {
        if (sector >= count) throw std::out_of_range("invalid deposit sector");
        return remaining / count + (sector < remaining % count);
    }
};

} // namespace sim
