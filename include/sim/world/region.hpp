#pragma once

#include "sim/physics/vec2.hpp"
#include "travel/model.hpp"

#include <cstdint>

namespace sim {

struct GeneratedRegionProfile {
    double star_mass{1.0e29};
    double star_radius{1.0e8};
    double beacon_orbit_radius{2.5e9};
    double activation_radius{1.0e7};
    double safe_exit_radius{1.0e6};
    double link_ly_per_second{100};
    Vec2 galaxy_origin{3.8e6, 0};
    Vec2 galaxy_lane_spacing{6.0e5, 4.0e5};
    std::uint32_t galaxy_rows{3};
};

struct GeneratedRegionEntry {
    std::uint32_t departure_beacon{};
    std::uint32_t target_galaxy{};
    std::uint32_t target_source_id{};
    bool reverse{true};
    double seconds{1.0};
    double distance_ly{};
    double risk{};
    travel::Resources use;
};

} // namespace sim
