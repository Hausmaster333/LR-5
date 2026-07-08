#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace sim {

enum class WarpState {
    Idle,
    Preparing,
    Opening,
    Transit,
    Exiting,
    Cooldown
};

struct WarpDrive {
    WarpState state{WarpState::Idle};

    double state_timer{0.0};
    double preparation_duration{6.0};
    double opening_duration{1.0};
    double transit_duration{0.7};
    double exit_duration{1.0};
    double cooldown_duration{3.0};

    std::vector<std::uint32_t> route_beacon_ids;
    std::size_t current_route_index{0};

    bool active() const { return state != WarpState::Idle; }
};

struct WarpCommandResult {
    bool success{false};
    std::string error;
};

} // namespace sim
