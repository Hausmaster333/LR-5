#pragma once

#include "sim/physics/constants.hpp"

namespace sim {

template <bool ReadOnly>
double MissileView<ReadOnly>::mass_flow_at_full_thrust() const {
    return specific_impulse > 0.0
        ? maximum_thrust / (specific_impulse * constants::standard_gravity)
        : 0.0;
}

template <bool ReadOnly>
bool MissileView<ReadOnly>::can_track(const Vec2& position) const {
    return (position - body.position).length() <= seeker_range;
}

} // namespace sim
