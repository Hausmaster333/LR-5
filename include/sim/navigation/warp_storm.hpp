#pragma once

#include "sim/navigation/navigation_network.hpp"
#include "sim/physics/vec2.hpp"
#include <cstdint>
#include <optional>

namespace sim {

// Координаты фронта и скорость заданы в световых годах и световых годах в секунду.
// Коридор идентифицируется одним из двух направлений пары установок.
struct WarpStorm {
    using SnapshotStorage = void;
    std::optional<graph::EdgeId> corridor;
    std::uint32_t galaxy{};
    Vec2 origin{};
    Vec2 velocity{};
    double radius{18};
    double peak{1};
    travel::Tick start{};
    travel::Tick duration{90 * travel::ticks_per_second};
    bool predictable{true};

    travel::Tick end() const noexcept { return start + duration; }
    Vec2 center(travel::Tick time) const;
    double intensity(travel::Tick time) const;
    double exposure(Vec2 from, Vec2 to, travel::Tick time) const;
};

struct WarpWeather {
    double strength{};
    travel::Tick clears{};
    bool blocked{};
    bool warning{};
};

bool storm_blocks(double strength, double protection);

} // namespace sim
