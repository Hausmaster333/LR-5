#pragma once

#include "sim/event_scheduler.hpp"
#include "travel/tick.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace sim {

class SimulationClock {
    private:
        SimTick current{};
        long double fraction{};
        double published_time{};

    public:
        SimTick tick() const noexcept { return current; }
        double time() const noexcept { return published_time; }

        SimTick prepare_step(double time_step) {
            constexpr long double rate = travel::ticks_per_second;
            constexpr long double epsilon = 1.0e-12L;
            const auto ticks = fraction + static_cast<long double>(time_step) * rate;
            const auto whole = std::floor(ticks + epsilon);
            if (whole >= std::ldexp(1.0L, std::numeric_limits<SimTick>::digits)
                || static_cast<SimTick>(whole) > std::numeric_limits<SimTick>::max() - current)
                throw std::overflow_error("simulation time exhausted");
            fraction = std::max(0.0L, ticks - whole);
            return current + static_cast<SimTick>(whole);
        }

        // Планировщик может пройти только границы реально имеющихся событий.
        void advance_to(SimTick value) noexcept { current = value; }
        void publish() noexcept {
            published_time = static_cast<double>((current + fraction) / travel::ticks_per_second);
        }
};

} // namespace sim
