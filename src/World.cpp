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

namespace {

struct OrbitSample {
    Vec2 position;
    Vec2 velocity;
};

OrbitSample sample_orbit(const Orbit& orbit, double parent_mass, double time) {
    if (orbit.semi_major_axis <= 0.0 || parent_mass <= 0.0) return {};

    const double gravitational_parameter = constants::gravitational_constant * parent_mass;
    const double mean_motion = std::sqrt(
        gravitational_parameter / std::pow(orbit.semi_major_axis, 3.0)
    );
    const double initial_eccentric_anomaly = eccentric_anomaly_from_true(
        orbit.initial_true_anomaly, orbit.eccentricity
    );
    const double initial_mean_anomaly = initial_eccentric_anomaly
        - orbit.eccentricity * std::sin(initial_eccentric_anomaly);
    const double mean_anomaly = std::remainder(
        initial_mean_anomaly + mean_motion * (time - orbit.epoch), 2.0 * constants::pi
    );
    const double eccentric_anomaly = solve_eccentric_anomaly(mean_anomaly, orbit.eccentricity);
    const double cosine = std::cos(eccentric_anomaly);
    const double sine = std::sin(eccentric_anomaly);
    const double axis_ratio = std::sqrt(1.0 - orbit.eccentricity * orbit.eccentricity);
    const double scale = mean_motion * orbit.semi_major_axis / (1.0 - orbit.eccentricity * cosine);
    return {
        rotated({orbit.semi_major_axis * (cosine - orbit.eccentricity),
                 orbit.semi_major_axis * axis_ratio * sine}, orbit.argument_of_periapsis),
        rotated({-scale * sine, scale * axis_ratio * cosine}, orbit.argument_of_periapsis)
    };
}

}

Vec2 OrbitalMotionSystem::orbit_position(const Orbit& orbit, double parent_mass, double time) {
    return sample_orbit(orbit, parent_mass, time).position;
}

Vec2 OrbitalMotionSystem::orbit_velocity(const Orbit& orbit, double parent_mass, double time) {
    return sample_orbit(orbit, parent_mass, time).velocity;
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

        const auto sample = sample_orbit(body.orbit, parent->mass, time);
        body.body.position = parent->body.position + sample.position;
        body.body.velocity = parent->body.velocity + sample.velocity;
        body.body.mass = body.mass;
    }

    for (NavigationBeacon& beacon : system.navigation_beacons) {
        beacon.previous_position = beacon.body.position;

        const CelestialBody* parent = find_celestial_body(system, beacon.parent_body_id);

        if (!parent) {
            continue;
        }

        const auto sample = sample_orbit(beacon.orbit, parent->mass, time);
        beacon.body.position = parent->body.position + sample.position;
        beacon.body.velocity = parent->body.velocity + sample.velocity;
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
