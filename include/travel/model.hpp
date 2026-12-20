#pragma once

#include "graph/types.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

namespace travel {

using Tick = std::uint64_t;
inline constexpr Tick ticks_per_second = 120;

struct Resources {
    double fuel_kg{};
    double energy_j{};
};

struct Metrics {
    Tick duration{};
    Resources use;
    double hazard{};
};

struct Profile {
    double seconds_weight{1};
    double fuel_kg_weight{};
    double energy_j_weight{};
    double hazard_weight{};
};

enum class Passage {
    Corridor,
    Gate
};

struct Link {
    Passage passage{Passage::Corridor};
    std::uint32_t gate_id{};
    bool open{true};
    bool allowed{true};
    Metrics metrics;
    bool duration_overflow{};
};

struct Quote {
    Metrics metrics;
    double cost{};
};

struct RouteLeg {
    graph::EdgeId edge;
    graph::VertexId from;
    graph::VertexId to;
    Quote quote;
};


inline bool valid_quantity(double x) {
    return std::isfinite(x) && x >= 0;
}

inline std::optional<Tick> duration_ticks(double seconds) {
    if (!std::isfinite(seconds) || seconds <= 0) return std::nullopt;
    constexpr auto limit = static_cast<long double>(std::numeric_limits<Tick>::max());
    const auto ticks = std::ceil(static_cast<long double>(seconds) * ticks_per_second);
    if (ticks >= limit) return std::nullopt;
    return static_cast<Tick>(ticks);
}

inline bool can_pay(Resources available, Resources use) {
    return valid_quantity(available.fuel_kg) && valid_quantity(available.energy_j)
        && valid_quantity(use.fuel_kg) && valid_quantity(use.energy_j)
        && available.fuel_kg >= use.fuel_kg && available.energy_j >= use.energy_j;
}

inline Resources conservative_debit(Resources use) {
    return {std::ceil(use.fuel_kg), std::ceil(use.energy_j)};
}

inline bool debit(Resources& remaining, Resources use) {
    if (!can_pay(remaining, use)) return false;
    remaining.fuel_kg -= use.fuel_kg;
    remaining.energy_j -= use.energy_j;
    return true;
}

// Оценка работает только по переданному снимку и не меняет его.
struct TravelModel {
    static std::optional<Quote> estimate(const Link& link, const Profile& profile) {
        const auto& m = link.metrics;
        if (!link.open || !link.allowed || m.duration == 0
            || (link.passage == Passage::Gate && link.gate_id == 0)
            || !valid_quantity(m.use.fuel_kg) || !valid_quantity(m.use.energy_j)
            || !valid_quantity(m.hazard)
            || !valid_quantity(profile.seconds_weight) || !valid_quantity(profile.fuel_kg_weight)
            || !valid_quantity(profile.energy_j_weight) || !valid_quantity(profile.hazard_weight)) {
            return std::nullopt;
        }
        const auto cost = (static_cast<double>(m.duration) / static_cast<double>(ticks_per_second))
            * profile.seconds_weight + m.use.fuel_kg * profile.fuel_kg_weight
            + m.use.energy_j * profile.energy_j_weight + m.hazard * profile.hazard_weight;
        if (!valid_quantity(cost)) return std::nullopt;
        return Quote{m, cost};
    }
};

} // namespace travel
