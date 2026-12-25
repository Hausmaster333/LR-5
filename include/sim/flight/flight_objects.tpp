#pragma once

namespace sim {

template <bool ReadOnly>
std::uint64_t WarpView<ReadOnly>::transit_id() const noexcept {
    const auto* transit = std::get_if<InTransit>(&location.value);
    return transit ? transit->transit_id : 0;
}

template <bool ReadOnly>
void WarpView<ReadOnly>::operator=(WarpDrive value) requires (!ReadOnly) {
    auto& target = write();
    target.state = value.state;
    target.issue = value.issue;
    target.automatic_replan = value.automatic_replan;
    target.state_timer = value.state_timer;
    target.phase_ticks = value.phase_ticks;
    target.transit_ticks = value.transit_ticks;
    target.admitted_tick = value.admitted_tick;
    target.preparation_duration = value.preparation_duration;
    target.transit_duration = value.transit_duration;
    target.route = std::move(value.route);
    target.current_route_index = value.current_route_index;
    target.entry_storm = 0;
    target.delay_ticks = 0;
    target.exit_offset = {};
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
