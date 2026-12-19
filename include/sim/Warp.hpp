#pragma once

#include "sim/Navigation.hpp"

#include <cstddef>
#include <cstdint>
#include <string>

namespace sim {

enum class WarpState {
    Idle,
    Preparing,
    Opening,
    Transit,
    Exiting,
    Cooldown
};

enum class WarpIssue {
    None,
    Cancelled,
    ShipUnavailable,
    DepartureChanged,
    NoFeasibleRoute,
    WaitingGate,
    WaitingExit,
    GateClosed,
    AccessDenied,
    InsufficientResources
};

struct WarpDrive {
    WarpState state{WarpState::Idle};
    WarpIssue issue{WarpIssue::None};
    bool automatic_replan{true};

    double state_timer{0.0};
    travel::Tick phase_ticks{};
    travel::Tick transit_ticks{};
    travel::Tick admitted_tick{};
    std::uint64_t transit_id{};
    double preparation_duration{6.0};
    double opening_duration{1.0};
    double transit_duration{0.7};
    double exit_duration{1.0};
    double cooldown_duration{3.0};

    Route route;
    std::size_t current_route_index{0};
    std::uint32_t reserved_gate{};
    std::uint64_t request_order{};

    double elapsed_seconds(travel::Tick now) const noexcept {
        if (state != WarpState::Transit || now < admitted_tick) return state_timer;
        return static_cast<double>(now - admitted_tick) / travel::ticks_per_second;
    }

    bool active() const { return state != WarpState::Idle; }
};

struct WarpCommandResult {
    bool success{false};
    std::string error;
    WarpIssue issue{WarpIssue::None};
};

} // namespace sim
