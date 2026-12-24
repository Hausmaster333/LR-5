#pragma once

namespace sim {

template <bool ReadOnly>
std::uint64_t WarpView<ReadOnly>::transit_id() const noexcept {
    const auto* transit = std::get_if<InTransit>(&location.value);
    return transit ? transit->transit_id : 0;
}

template <bool ReadOnly>
void WarpView<ReadOnly>::operator=(WarpDrive value) requires (!ReadOnly) {
    execution.state = value.state;
    execution.issue = value.issue;
    execution.automatic_replan = value.automatic_replan;
    execution.state_timer = value.state_timer;
    execution.phase_ticks = value.phase_ticks;
    execution.transit_ticks = value.transit_ticks;
    execution.admitted_tick = value.admitted_tick;
    execution.preparation_duration = value.preparation_duration;
    execution.transit_duration = value.transit_duration;
    execution.route = std::move(value.route);
    execution.current_route_index = value.current_route_index;
}

template <bool ReadOnly>
WarpDrive WarpView<ReadOnly>::idle_with_settings() const {
    WarpDrive result;
    result.opening_duration = settings.opening_duration;
    result.exit_duration = settings.exit_duration;
    result.cooldown_duration = settings.cooldown_duration;
    result.preparation_duration = settings.nominal_preparation;
    result.transit_duration = settings.nominal_transit;
    return result;
}

template <bool ReadOnly>
double WarpView<ReadOnly>::elapsed_seconds(travel::Tick now) const noexcept {
    if (execution.state != WarpState::Transit || now < execution.admitted_tick) return execution.state_timer;
    return static_cast<double>(now - execution.admitted_tick) / travel::ticks_per_second;
}

template <bool ReadOnly>
double WarpView<ReadOnly>::transit_progress_at(travel::Tick now) const noexcept {
    if (execution.state != WarpState::Transit || now <= execution.admitted_tick || !execution.transit_ticks) return 0.0;
    const auto elapsed = now - execution.admitted_tick;
    return elapsed >= execution.transit_ticks ? 1.0 : static_cast<double>(elapsed) / static_cast<double>(execution.transit_ticks);
}


template <bool ReadOnly>
void FlightState<ReadOnly>::enter_transit(std::uint64_t transit_id) requires (!ReadOnly) {
    location.value = InTransit{transit_id, current_system_id};
}

} // namespace sim
