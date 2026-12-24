#include "sim/world/orbital_motion.hpp"
#include "sim/world/celestial_objects.hpp"
#include "sim/physics/constants.hpp"
#include "sim/world/star_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>
#include <unordered_map>

namespace sim {

static double eccentric_anomaly_from_true(double true_anomaly, double eccentricity) {
    return 2.0 * std::atan2(
        std::sqrt(1.0 - eccentricity) * std::sin(true_anomaly * 0.5),
        std::sqrt(1.0 + eccentricity) * std::cos(true_anomaly * 0.5)
    );
}

static long double kepler_mean(long double eccentric, long double anomaly) {
    // Здесь прямое E - e*sin(E) теряет значащие разряды при e → 1.
    const auto square = anomaly * anomaly;
    const auto defect = std::abs(anomaly) < 0.125L
        ? anomaly * square * (1.0L/6.0L + square * (-1.0L/120.0L + square *
            (1.0L/5040.0L + square * (-1.0L/362880.0L + square *
             (1.0L/39916800.0L - square/6227020800.0L)))))
        : anomaly - std::sin(anomaly);
    return (1.0L - eccentric) * anomaly + eccentric * defect;
}

static double solve_eccentric_anomaly(double mean_anomaly, double eccentricity) {
    if (eccentricity < 0.5) {
        double anomaly = mean_anomaly;
        for (int iteration = 0; iteration < 8; ++iteration) {
            const double function = anomaly - eccentricity * std::sin(anomaly) - mean_anomaly;
            const double derivative = 1.0 - eccentricity * std::cos(anomaly);
            const double next = anomaly - function / derivative;
            if (next == anomaly) break;
            anomaly = next;
        }
        // При умеренном e производная ≥ 0.5: невязка ограничивает ошибку E.
        if (std::abs(anomaly - eccentricity * std::sin(anomaly) - mean_anomaly) <=
            4 * std::numeric_limits<double>::epsilon()) return anomaly;
    }
    const long double mean = mean_anomaly;
    const long double eccentric = eccentricity;
    long double lo = -std::numbers::pi_v<long double>;
    long double hi = std::numbers::pi_v<long double>;
    long double anomaly = mean;
    for (int iteration = 0; iteration < 160; ++iteration) {
        const auto residual = kepler_mean(eccentric, anomaly) - mean;
        if (residual == 0) return static_cast<double>(anomaly);
        if (residual < 0) lo = anomaly;
        else hi = anomaly;
        const auto midpoint = lo + (hi - lo) / 2;
        if (midpoint == lo || midpoint == hi ||
            static_cast<double>(lo) == static_cast<double>(hi)) return static_cast<double>(midpoint);
        const auto sine_half = std::sin(anomaly / 2);
        const auto derivative = 1 - eccentric + 2 * eccentric * sine_half * sine_half;
        const auto candidate = anomaly - residual / derivative;
        if (candidate == anomaly) return static_cast<double>(anomaly);
        // Шаг Ньютона вблизи нуля может сразу приблизить корень на много порядков.
        // Периодическое деление скобки гарантирует сходимость вдали от корня.
        anomaly = iteration % 4 != 3 && candidate > lo && candidate < hi
            ? candidate : midpoint;
    }
    throw std::domain_error("orbit: eccentric anomaly did not converge");
}

namespace {

struct OrbitSample {
    Vec2 position;
    Vec2 velocity;
};

OrbitCoefficients prepare_orbit(const Orbit& orbit, double parent_mass) {
    const double gravitational_parameter = constants::gravitational_constant * parent_mass;
    const double mean_motion = std::sqrt(
        gravitational_parameter / std::pow(orbit.semi_major_axis, 3.0)
    );
    const double initial_eccentric_anomaly = eccentric_anomaly_from_true(
        orbit.initial_true_anomaly, orbit.eccentricity
    );
    const double initial_mean_anomaly = orbit.eccentricity < 0.5
        ? initial_eccentric_anomaly - orbit.eccentricity * std::sin(initial_eccentric_anomaly)
        : static_cast<double>(kepler_mean(orbit.eccentricity, initial_eccentric_anomaly));
    return {mean_motion, initial_mean_anomaly, std::sqrt(1.0 - orbit.eccentricity * orbit.eccentricity),
            std::cos(orbit.argument_of_periapsis), std::sin(orbit.argument_of_periapsis)};
}

OrbitSample sample_orbit(const Orbit& orbit, double parent_mass, double time,
                         const OrbitCoefficients* prepared = nullptr) {
    if (orbit.semi_major_axis <= 0.0 || parent_mass <= 0.0) return {};
    const auto coefficients = prepared && prepared->mean_motion > 0
        ? *prepared : prepare_orbit(orbit, parent_mass);
    const auto mean_motion = coefficients.mean_motion;
    const auto initial_mean_anomaly = coefficients.initial_mean_anomaly;
    const double elapsed = time - orbit.epoch;
    const double phase = initial_mean_anomaly + mean_motion * elapsed;
    if (!std::isfinite(elapsed) || !std::isfinite(phase))
        throw std::domain_error("orbit: nonfinite phase or elapsed time");
    const double eccentricity = orbit.eccentricity;
    if (eccentricity >= 0.5 && phase == initial_mean_anomaly) {
        // У апоцентра округление E и M скрывает малую продольную скорость.
        // Когда фаза ещё не изменилась, вычисляем позу из заданной истинной аномалии.
        const double theta = orbit.initial_true_anomaly;
        const double half_cosine = std::cos(theta * 0.5);
        const double cosine_sum = 2.0 * half_cosine * half_cosine;
        const double defect = 1.0 - eccentricity;
        const double parameter = orbit.semi_major_axis * defect * (1.0 + eccentricity);
        const double radius = parameter / (defect + eccentricity * cosine_sum);
        const double speed_scale = std::sqrt(constants::gravitational_constant * parent_mass) / std::sqrt(parameter);
        const double sine = std::sin(theta);
        return {
            rotated({radius * std::cos(theta), radius * sine}, orbit.argument_of_periapsis),
            rotated({-speed_scale * sine, speed_scale * (cosine_sum - defect)},
                orbit.argument_of_periapsis)
        };
    }
    const double mean_anomaly = std::remainder(phase, 2.0 * constants::pi);
    const double eccentric_anomaly = eccentricity == 0 ? mean_anomaly : solve_eccentric_anomaly(mean_anomaly, eccentricity);
    const double cosine = std::cos(eccentric_anomaly);
    const double sine = std::sin(eccentric_anomaly);
    double radial_factor = 1.0 - eccentricity * cosine;
    double along_axis = cosine - eccentricity;
    double axis_ratio = coefficients.axis_ratio;
    if (eccentricity >= 0.5) {
        const double half_sine = std::sin(eccentric_anomaly * 0.5);
        const double cosine_defect = 2.0 * half_sine * half_sine;
        const double eccentricity_defect = 1.0 - eccentricity;
        radial_factor = eccentricity_defect + eccentricity * cosine_defect;
        along_axis = eccentricity_defect - cosine_defect;
        axis_ratio = std::sqrt(eccentricity_defect * (1.0 + eccentricity));
    }
    const double scale = mean_motion * orbit.semi_major_axis / radial_factor;
    const auto rotate = [&](double x, double y) {
        return Vec2{x * coefficients.cosine - y * coefficients.sine,
                    x * coefficients.sine + y * coefficients.cosine};
    };
    return {rotate(orbit.semi_major_axis * along_axis, orbit.semi_major_axis * axis_ratio * sine),
            rotate(-scale * sine, scale * axis_ratio * cosine)};
}

}

Vec2 OrbitalMotionSystem::orbit_position(const Orbit& orbit, double parent_mass, double time) {
    return sample_orbit(orbit, parent_mass, time).position;
}

Vec2 OrbitalMotionSystem::orbit_velocity(const Orbit& orbit, double parent_mass, double time) {
    return sample_orbit(orbit, parent_mass, time).velocity;
}

bool OrbitalMotionSystem::valid_orbit(const Orbit& orbit, double parent_mass) {
    if (!std::isfinite(orbit.semi_major_axis) || orbit.semi_major_axis <= 0.0 ||
        !std::isfinite(orbit.eccentricity) || orbit.eccentricity < 0.0 || orbit.eccentricity >= 1.0 ||
        !std::isfinite(orbit.argument_of_periapsis) || !std::isfinite(orbit.initial_true_anomaly) ||
        !std::isfinite(orbit.epoch) || !std::isfinite(parent_mass) || parent_mass <= 0.0) {
        return false;
    }
    const double cube = std::pow(orbit.semi_major_axis, 3.0);
    const double mean_motion_squared = constants::gravitational_constant * parent_mass / cube;
    return std::isfinite(cube) && cube > 0.0 &&
        std::isfinite(mean_motion_squared) && mean_motion_squared > 0.0;
}

static std::vector<BodyOrbitStep> orbital_order(const auto& system) {
    const auto& bodies = system.celestial_bodies;
    std::unordered_map<std::uint32_t, std::size_t> by_id;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const auto& body = bodies[i];
        if (!std::isfinite(body.mass) || body.mass < 0 ||
            (body.type != CelestialBodyType::AsteroidBelt && body.mass == 0) ||
            !std::isfinite(body.radius) || body.radius < 0)
            throw std::invalid_argument("world: invalid body mass, radius or orbit");
        if (!by_id.emplace(body.id, i).second)
            throw std::invalid_argument("world: duplicate orbital body");
    }
    std::vector<std::optional<std::size_t>> parents(bodies.size());
    std::size_t roots = 0;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (!bodies[i].parent_body_id) {
            if (++roots != 1) throw std::invalid_argument("world: multiple independent orbital centres");
        } else {
            const auto parent = by_id.find(*bodies[i].parent_body_id);
            if (parent == by_id.end()) throw std::invalid_argument("world: unknown orbital parent");
            if (!OrbitalMotionSystem::valid_orbit(bodies[i].orbit, bodies[parent->second].mass)) {
                throw std::invalid_argument("world: invalid body orbit or parent mass");
            }
            parents[i] = parent->second;
        }
    }
    for (const auto& region : system.orbital_regions) {
        const auto parent = by_id.find(region.parent_body_id);
        if (parent == by_id.end()) throw std::invalid_argument("world: unknown region parent");
        const auto& center = bodies[parent->second];
        const bool ring = region.kind == OrbitalRegionKind::PlanetaryRing && center.type == CelestialBodyType::Planet;
        const bool belt = region.kind == OrbitalRegionKind::AsteroidBelt && center.type == CelestialBodyType::Star;
        if ((!ring && !belt) || !(region.inner_radius_m > center.radius &&
            region.outer_radius_m > region.inner_radius_m && std::isfinite(region.outer_radius_m)))
            throw std::invalid_argument("world: invalid orbital region");
    }
    for (const auto& beacon : system.navigation_beacons) {
        const auto parent = by_id.find(beacon.parent_body_id);
        if (parent == by_id.end() || bodies[parent->second].mass <= 0 ||
            !OrbitalMotionSystem::valid_orbit(beacon.orbit, bodies[parent->second].mass) || !std::isfinite(beacon.activation_radius) ||
            !std::isfinite(beacon.safe_exit_radius) || beacon.safe_exit_radius < 0 ||
            beacon.activation_radius < beacon.safe_exit_radius)
            throw std::invalid_argument("world: invalid beacon orbit or activation radius");
    }
    enum class Visit { Fresh, Active, Done };
    std::vector<Visit> visited(bodies.size(), Visit::Fresh);
    std::vector<std::size_t> chain;
    std::vector<BodyOrbitStep> work;
    work.reserve(bodies.size());
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        auto cursor = i;
        while (visited[cursor] != Visit::Done) {
            if (visited[cursor] == Visit::Active) throw std::invalid_argument("world: orbital parent cycle");
            visited[cursor] = Visit::Active;
            chain.push_back(cursor);
            if (!parents[cursor]) break;
            cursor = *parents[cursor];
        }
        while (!chain.empty()) {
            const auto child = chain.back();
            chain.pop_back();
            work.push_back({child, parents[child]});
            visited[child] = Visit::Done;
        }
    }
    return work;
}

std::vector<BodyOrbitStep> OrbitalMotionSystem::build_order(const StarSystem& system) {
    return orbital_order(system);
}

std::vector<BodyOrbitStep> OrbitalMotionSystem::build_order(const WorldSystem& system) {
    auto order = orbital_order(system);
    // В опубликованной системе элементы орбит постоянны. Для изменяемых описаний
    // StarSystem расчёт остаётся прямым, без кэширования параметров.
    for (auto& step : order) {
        if (!step.parent) continue;
        step.coefficients = prepare_orbit(system.celestial_bodies[step.body].orbit,
                                          system.celestial_bodies[*step.parent].mass);
    }
    return order;
}

void OrbitalMotionSystem::update(StarSystem& system, double time, std::span<const BodyOrbitSample> overrides) {
    const auto order = build_order(system);
    update(system, time, overrides, order);
}

static void update_orbits(auto& system, double time, std::span<const BodyOrbitSample> overrides,
    std::span<const BodyOrbitStep> order) {
    auto& bodies = system.celestial_bodies;
    const auto advance = [&](auto& body, const auto* parent, const OrbitCoefficients& coefficients) {
        body.previous_position = body.body.position;
        if constexpr (requires { body.previous_angle; }) body.previous_angle = body.body.angle;
        else body.body.mass = body.mass;
        if (!overrides.empty()) {
            const auto pose = std::ranges::find(overrides, body.id, &BodyOrbitSample::id);
            if (pose != overrides.end()) {
                body.body.position = pose->position;
                body.body.velocity = pose->velocity;
                return;
            }
        }
        if (!body.parent_body_id) {
            body.body.position = {};
            body.body.velocity = {};
        } else if (parent) {
            const auto sample = sample_orbit(body.orbit, parent->mass, time, &coefficients);
            body.body.position = parent->body.position + sample.position;
            body.body.velocity = parent->body.velocity + sample.velocity;
        }
    };
    for (const auto& step : order) {
        const auto* parent = step.parent ? &bodies[*step.parent] : nullptr;
        advance(bodies[step.body], parent, step.coefficients);
    }

    for (auto& beacon : system.navigation_beacons) {
        beacon.previous_position = beacon.body.position;
        if constexpr (requires { beacon.previous_angle; }) beacon.previous_angle = beacon.body.angle;

        const auto* parent = find_celestial_body(std::as_const(system), beacon.parent_body_id);

        if (!parent) {
            continue;
        }

        const auto sample = sample_orbit(beacon.orbit, parent->mass, time);
        beacon.body.position = parent->body.position + sample.position;
        beacon.body.velocity = parent->body.velocity + sample.velocity;
    }
}

void OrbitalMotionSystem::update(StarSystem& system, double time, std::span<const BodyOrbitSample> overrides,
    std::span<const BodyOrbitStep> order) {
    update_orbits(system, time, overrides, order);
}

void OrbitalMotionSystem::update(WorldSystem& system, double time, std::span<const BodyOrbitSample> overrides,
    std::span<const BodyOrbitStep> order) {
    update_orbits(system, time, overrides, order);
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
