#pragma once

#include "sim/world/celestial_objects.hpp"
#include "sim/world/definition.hpp"

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace app {

struct PresentationProfile {
    std::function<sim::WorldDefinition()> build_world;
    std::optional<std::uint32_t> decorated_system;
    std::optional<std::uint32_t> ring_body;
    std::optional<std::uint32_t> gravity_control;
    bool lr5_demonstrations{};
    std::unordered_map<std::uint32_t, std::string> beacon_labels;
    std::vector<std::uint32_t> highlighted_gravity_sources;
    double ring_inner_radius{};
    double ring_outer_radius{};
    double companion_orbit_radius{};
    std::function<std::string(const sim::BeaconRead&)> initial_beacon_label;
};

PresentationProfile lr5_presentation();

} // namespace app
