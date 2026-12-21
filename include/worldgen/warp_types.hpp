#pragma once

#include "spatial/types.hpp"
#include "travel/model.hpp"
#include <cstdint>

namespace worldgen {

enum class WarpScale {
    Local,
    Interstellar
};

struct FreeWarpLeg {
    WarpScale scale;
    std::uint32_t scope;
    spatial::Id departure;
    spatial::Id arrival;
    travel::Quote quote;
};

struct FreeWarpProfile {
    double range{};
    double units_per_second{};
    double joules_per_unit{};
};

struct HybridProfile {
    FreeWarpProfile local;
    FreeWarpProfile interstellar;
};

} // namespace worldgen
