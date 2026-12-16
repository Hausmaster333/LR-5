#include "agents/approach.hpp"
#include <stdexcept>
#include <cmath>

static void require(bool condition) {
    if (!condition) throw std::runtime_error("civilian approach check failed");
}

int main() {
    using namespace agents;
    const ApproachLimits limits{10, 100, 8, 2, 1, 5, 120, 12};
    ApproachSample s{{40, 0}, {0, 3}, 50, 0, 0, true, true};
    auto a = civilian_approach(s, limits);
    require(a.status == ApproachStatus::Steering && a.acceleration.x > 0 && a.acceleration.y < 0);
    require(std::hypot(a.acceleration.x, a.acceleration.y) <= limits.acceleration + 1e-12);
    s.offset = {8, 0};
    a = civilian_approach(s, limits);
    require(a.status == ApproachStatus::Steering && a.acceleration.y < 0);
    s.relative_velocity = {0, 0.5};
    require(civilian_approach(s, limits).status == ApproachStatus::Arrived);
    s.offset = {40, 0};
    const auto rejected = [&](ApproachSample bad) {
        require(civilian_approach(bad, limits).status == ApproachStatus::Rejected);
    };
    auto bad = s; bad.authorized = false; rejected(bad);
    bad = s; bad.same_scene = false; rejected(bad);
    bad = s; bad.fuel = limits.reserve; rejected(bad);
    bad = s; bad.elapsed = limits.total_ticks; rejected(bad);
    bad = s; bad.stalled = limits.stalled_ticks; rejected(bad);
    bad = s; bad.offset.x = -101; rejected(bad);
    bad = s; bad.offset.x = std::nan(""); rejected(bad);
}
