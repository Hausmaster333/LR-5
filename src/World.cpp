#include "sim/World.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

static double eccentric_anomaly_from_true(double true_anomaly, double eccentricity) {
    return 2.0 * std::atan2(
        std::sqrt(1.0 - eccentricity) * std::sin(true_anomaly * 0.5),
        std::sqrt(1.0 + eccentricity) * std::cos(true_anomaly * 0.5)
    );
}

static double solve_eccentric_anomaly(double mean_anomaly, double eccentricity) {
    double anomaly = mean_anomaly;

    for (int iteration = 0; iteration < 8; iteration++) {
        const double function = anomaly - eccentricity * std::sin(anomaly) - mean_anomaly;
        const double derivative = 1.0 - eccentricity * std::cos(anomaly);

        anomaly -= function / derivative;
    }

    return anomaly;
}

Vec2 OrbitalMotionSystem::orbit_position(
    const Orbit& orbit,
    double parent_mass,
    double time
) {
    if (orbit.semi_major_axis <= 0.0 || parent_mass <= 0.0) {
        return {};
    }

    const double gravitational_parameter = constants::gravitational_constant * parent_mass;
    const double mean_motion = std::sqrt(
        gravitational_parameter / std::pow(orbit.semi_major_axis, 3.0)
    );
    const double initial_eccentric_anomaly = eccentric_anomaly_from_true(
        orbit.initial_true_anomaly,
        orbit.eccentricity
    );
    const double initial_mean_anomaly = initial_eccentric_anomaly
        - orbit.eccentricity * std::sin(initial_eccentric_anomaly);
    const double mean_anomaly = std::remainder(
        initial_mean_anomaly + mean_motion * (time - orbit.epoch),
        2.0 * constants::pi
    );
    const double eccentric_anomaly = solve_eccentric_anomaly(
        mean_anomaly,
        orbit.eccentricity
    );

    const double local_x = orbit.semi_major_axis
        * (std::cos(eccentric_anomaly) - orbit.eccentricity);
    const double local_y = orbit.semi_major_axis
        * std::sqrt(1.0 - orbit.eccentricity * orbit.eccentricity)
        * std::sin(eccentric_anomaly);

    return rotated({local_x, local_y}, orbit.argument_of_periapsis);
}

Vec2 OrbitalMotionSystem::orbit_velocity(
    const Orbit& orbit,
    double parent_mass,
    double time
) {
    if (orbit.semi_major_axis <= 0.0 || parent_mass <= 0.0) {
        return {};
    }

    const double gravitational_parameter = constants::gravitational_constant * parent_mass;
    const double mean_motion = std::sqrt(
        gravitational_parameter / std::pow(orbit.semi_major_axis, 3.0)
    );
    const double initial_eccentric_anomaly = eccentric_anomaly_from_true(
        orbit.initial_true_anomaly,
        orbit.eccentricity
    );
    const double initial_mean_anomaly = initial_eccentric_anomaly
        - orbit.eccentricity * std::sin(initial_eccentric_anomaly);
    const double mean_anomaly = std::remainder(
        initial_mean_anomaly + mean_motion * (time - orbit.epoch),
        2.0 * constants::pi
    );
    const double eccentric_anomaly = solve_eccentric_anomaly(
        mean_anomaly,
        orbit.eccentricity
    );

    const double denominator = 1.0 - orbit.eccentricity
        * std::cos(eccentric_anomaly);
    const double scale = mean_motion * orbit.semi_major_axis / denominator;
    const double local_x = -scale * std::sin(eccentric_anomaly);
    const double local_y = scale
        * std::sqrt(1.0 - orbit.eccentricity * orbit.eccentricity)
        * std::cos(eccentric_anomaly);

    return rotated({local_x, local_y}, orbit.argument_of_periapsis);
}

void OrbitalMotionSystem::update(StarSystem& system, double time) {
    for (CelestialBody& body : system.celestial_bodies) {
        body.previous_position = body.body.position;

        if (!body.parent_body_id) {
            body.body.position = {};
            body.body.velocity = {};
            body.body.mass = body.mass;
            continue;
        }

        const CelestialBody* parent = find_celestial_body(system, *body.parent_body_id);

        if (!parent) {
            continue;
        }

        body.body.position = parent->body.position
            + orbit_position(body.orbit, parent->mass, time);
        body.body.velocity = parent->body.velocity
            + orbit_velocity(body.orbit, parent->mass, time);
        body.body.mass = body.mass;
    }

    for (NavigationBeacon& beacon : system.navigation_beacons) {
        beacon.previous_position = beacon.body.position;

        const CelestialBody* parent = find_celestial_body(system, beacon.parent_body_id);

        if (!parent) {
            continue;
        }

        beacon.body.position = parent->body.position
            + orbit_position(beacon.orbit, parent->mass, time);
        beacon.body.velocity = parent->body.velocity
            + orbit_velocity(beacon.orbit, parent->mass, time);
    }
}

const CelestialBody* find_celestial_body(
    const StarSystem& system,
    std::uint32_t body_id
) {
    const auto iterator = std::find_if(
        system.celestial_bodies.begin(),
        system.celestial_bodies.end(),
        [body_id](const CelestialBody& body) {
            return body.id == body_id;
        }
    );

    return iterator == system.celestial_bodies.end() ? nullptr : &*iterator;
}

CelestialBody* find_celestial_body(
    StarSystem& system,
    std::uint32_t body_id
) {
    const auto iterator = std::find_if(
        system.celestial_bodies.begin(),
        system.celestial_bodies.end(),
        [body_id](const CelestialBody& body) {
            return body.id == body_id;
        }
    );

    return iterator == system.celestial_bodies.end() ? nullptr : &*iterator;
}

const NavigationBeacon* find_navigation_beacon(
    const StarSystem& system,
    std::uint32_t beacon_id
) {
    const auto iterator = std::find_if(
        system.navigation_beacons.begin(),
        system.navigation_beacons.end(),
        [beacon_id](const NavigationBeacon& beacon) {
            return beacon.id == beacon_id;
        }
    );

    return iterator == system.navigation_beacons.end() ? nullptr : &*iterator;
}

NavigationBeacon* find_navigation_beacon(
    StarSystem& system,
    std::uint32_t beacon_id
) {
    const auto iterator = std::find_if(
        system.navigation_beacons.begin(),
        system.navigation_beacons.end(),
        [beacon_id](const NavigationBeacon& beacon) {
            return beacon.id == beacon_id;
        }
    );

    return iterator == system.navigation_beacons.end() ? nullptr : &*iterator;
}

} // namespace sim
