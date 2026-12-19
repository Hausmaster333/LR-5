#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include "travel/model.hpp"

namespace sim {

// Фронтенд формирует запрос времени, не меняет часы или состояние мира.
class FixedStepDriver {
    private:
        long double pending{};
        static constexpr long double tolerance = 1.0e-9L;

    public:
        template <class Step>
        std::size_t frame(double seconds, double speed, bool paused, std::size_t budget, Step step) {
            if (paused) return 0;
            if (!std::isfinite(seconds) || seconds < 0 || !std::isfinite(speed) || speed < 0) {
                throw std::invalid_argument("invalid frame time");
            }
            const auto requested = pending + static_cast<long double>(seconds) * speed * travel::ticks_per_second;
            if (!std::isfinite(requested) || requested >= std::ldexp(1.0L, std::numeric_limits<travel::Tick>::digits)) {
                throw std::overflow_error("frame backlog exceeds simulation clock");
            }
            pending = requested;
            std::size_t count = 0;
            while (count < budget && behind()) {
                step();
                pending = pending > 1 ? pending - 1 : 0;
                ++count;
            }
            return count;
        }

        bool behind() const noexcept { return pending + tolerance >= 1; }
};

}
