#pragma once

#include "travel/model.hpp"
#include "sim/physics/vec2.hpp"
#include "worldgen/warp_types.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

enum class RouteCostMode {
    Balanced,
    Fast,
    Safe,
    EarliestArrival
};

struct Expedition {
    std::uint32_t source;
    std::uint32_t destination;
    Vec2 exit;
    worldgen::FreeWarpProfile profile;
    // Относительная точка выхода следует за выбранным телом или маяком.
    std::optional<std::uint32_t> anchor{};
};

struct Route {
    bool success{false};
    std::string error;
    std::vector<std::uint32_t> node_ids;
    std::vector<std::uint32_t> beacon_ids;
    double total_estimated_time{0.0};
    double total_risk{0.0};
    double total_cost{0.0};
    std::vector<travel::RouteLeg> legs;
    RouteCostMode cost_mode{RouteCostMode::Balanced};
    std::uint64_t graph_revision{};
    std::vector<std::optional<worldgen::FreeWarpLeg>> implicit_legs;
    std::optional<worldgen::HybridProfile> hybrid_profile;
    std::optional<Expedition> expedition{};

    const worldgen::FreeWarpLeg* implicit_at(std::size_t i) const {
        return i < implicit_legs.size() && implicit_legs[i] ? &*implicit_legs[i] : nullptr;
    }
};

} // namespace sim
