#pragma once

#include "sim/world/definition.hpp"

#include <cstdint>
#include <functional>
#include <optional>

namespace app {

struct PresentationProfile {
    std::function<sim::WorldDefinition()> build_world;
    std::optional<std::uint32_t> decorated_system;
    std::optional<std::uint32_t> ring_body;
    std::optional<std::uint32_t> gravity_control;
    bool lr5_demonstrations{};
};

PresentationProfile lr5_presentation();

} // namespace app
