#pragma once


namespace sim {

struct Orbit {
    double semi_major_axis{0.0};
    double eccentricity{0.0};
    double argument_of_periapsis{0.0};
    double initial_true_anomaly{0.0};
    double epoch{0.0};
};

} // namespace sim
