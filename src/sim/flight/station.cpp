#include "sim/simulation.hpp"
#include "../physics/gravity_frame.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sim {

struct OrbitMotion {
    BodyView<false> body;
    std::uint32_t current_system_id;
    std::uint32_t orbit_parent_body_id;
    const Orbit& target_orbit;
    StationTelemetry& telemetry;
    bool stationkeeping_enabled;
    double stationkeeping_fuel_mass;
    double width;
    Vec2 center;
    const OrbitControlDefinition& control;

    Vec2 structural_origin() const { return body.position - rotated(center, body.angle); }
};

bool Simulation::valid_stationkeeping_target(std::uint32_t station_id) const {
    const auto& world = world_entities();
    const auto entity = world.resolve(station_id);
    const auto* local = std::get_if<InSystem>(&world.get<Location>(entity).value);
    const auto& target = world.get<StationOrbit>(entity);
    const auto& orbit = target.target_orbit;
    const auto* system = local ? map_system(local->system) : nullptr;
    const auto* parent = system ? find_celestial_body(*system, world.identity_of(target.parent)) : nullptr;
    if (!parent || !OrbitalMotionSystem::valid_orbit(orbit, parent->mass)) return false;
    const auto& station = world.get<Hull>(entity);
    double extent = std::hypot(station.width * 0.5, station.length * 0.5);
    for (const auto& collider : world.get<CollisionShape>(entity).colliders) {
        extent = std::max(extent, collider.local_center.length() + collider.radius);
    }
    if (!(orbit.semi_major_axis * (1.0-orbit.eccentricity) > parent->radius + extent)) return false;
    try {
        const auto position = parent->body.position +
            OrbitalMotionSystem::orbit_position(orbit, parent->mass, clock.time());
        const auto velocity = parent->body.velocity +
            OrbitalMotionSystem::orbit_velocity(orbit, parent->mass, clock.time());
        return std::isfinite(position.x) && std::isfinite(position.y) &&
            std::isfinite(velocity.x) && std::isfinite(velocity.y);
    } catch (const std::domain_error&) {
        return false;
    }
}

// Корректирует орбиту станции относительно ее родительского тела
void Simulation::apply_stationkeeping(
    OrbitMotion& station,
    double time_step
) {
    RigidBody2D controlled_point = station.body;
    controlled_point.position = station.structural_origin();
    controlled_point.velocity = point_velocity(
        station.body,
        controlled_point.position
    );
    station.telemetry.orbit = orbital_elements_relative_to(
        controlled_point,
        station.current_system_id,
        station.orbit_parent_body_id
    );

    if (!station.stationkeeping_enabled
        || station.stationkeeping_fuel_mass <= 0.0) {
        station.telemetry.stationkeeping_state = StationkeepingState::Off;
        return;
    }

    const WorldSystem* system = find_star_system(station.current_system_id);
    const CelestialRead* parent = system
        ? find_celestial_body(*system, station.orbit_parent_body_id)
        : nullptr;

    if (!parent) {
        station.telemetry.stationkeeping_state = StationkeepingState::Off;
        return;
    }

    const Vec2 parent_position = physical_celestial_position_at(
        station.current_system_id,
        parent->id,
        clock.time()
    );
    const Vec2 parent_velocity = physical_celestial_velocity_at(
        station.current_system_id,
        parent->id,
        clock.time()
    );
    const Vec2 target_relative_position = OrbitalMotionSystem::orbit_position(
        station.target_orbit,
        parent->mass,
        clock.time()
    );
    const Vec2 target_relative_velocity = OrbitalMotionSystem::orbit_velocity(
        station.target_orbit,
        parent->mass,
        clock.time()
    );
    const Vec2 target_position = parent_position + target_relative_position;
    const Vec2 target_velocity = parent_velocity + target_relative_velocity;
    const Vec2 position_error = target_position - controlled_point.position;
    const Vec2 velocity_error = target_velocity - controlled_point.velocity;
    station.telemetry.orbit.phase_error_distance = dot(
        position_error,
        perpendicular(target_relative_position.normalized())
    );
    const OrbitalElements& orbit = station.telemetry.orbit;

    const bool outside_deadband = std::abs(
        orbit.semi_major_axis - station.target_orbit.semi_major_axis
    ) > 250.0
        || std::abs(orbit.eccentricity - station.target_orbit.eccentricity)
            > 1.0e-5
        || position_error.length() > 2'000.0;

    if (!outside_deadband) {
        station.telemetry.stationkeeping_state = StationkeepingState::Idle;
        return;
    }

    const Vec2 radial = target_relative_position.normalized();
    const Vec2 tangent = perpendicular(radial);
    const double radial_command = dot(position_error, radial) * 2.0e-6
        + dot(velocity_error, radial) * 2.0e-3;
    const double tangential_command = dot(position_error, tangent) * 1.0e-6
        + dot(velocity_error, tangent) * 2.0e-3;
    const Vec2 requested_acceleration = limited(
        radial * radial_command + tangent * tangential_command,
        station.control.maximum_acceleration
    );
    const Vec2 requested_force = requested_acceleration * station.body.mass;
    const double requested_flow = requested_force.length()
        / (station.control.specific_impulse * constants::standard_gravity);
    const double available_scale = requested_flow > 0.0
        ? std::min(
            1.0,
            station.stationkeeping_fuel_mass / (requested_flow * time_step)
        )
        : 0.0;

    station.telemetry.stationkeeping_force = requested_force * available_scale;
    station.telemetry.stationkeeping_mass_flow = requested_flow * available_scale;
    station.telemetry.stationkeeping_state = StationkeepingState::Correcting;
    station.body.apply_force(station.telemetry.stationkeeping_force);
}

// Стабилизирует поворот станции реальной тягой
void Simulation::apply_station_attitude_control(
    OrbitMotion& station,
    double time_step
) {
    const auto available = station.stationkeeping_fuel_mass - station.telemetry.stationkeeping_mass_flow * time_step;
    if (available <= 0.0 || time_step <= 0.0) {
        return;
    }

    const double angle_error = normalize_angle(-station.body.angle);
    const double requested_angular_acceleration = clamp(
        angle_error * 2.0e-4 - station.body.angular_velocity * 2.0e-2,
        -station.control.maximum_angular_acceleration,
        station.control.maximum_angular_acceleration
    );

    if (std::abs(requested_angular_acceleration) <= 1e-12) {
        return;
    }

    const double requested_torque = requested_angular_acceleration
        * station.body.inertia;
    const double effective_lever = station.width * 0.5;
    const double equivalent_thrust = std::abs(requested_torque) / effective_lever;
    const double requested_flow = equivalent_thrust / (
        station.control.specific_impulse
        * constants::standard_gravity
    );
    const double available_scale = requested_flow > 0.0
        ? std::min(
            1.0,
            available / (requested_flow * time_step)
        )
        : 0.0;

    station.telemetry.attitude_control_torque = requested_torque * available_scale;
    station.telemetry.attitude_control_mass_flow = requested_flow * available_scale;
    station.body.accumulated_torque += station.telemetry.attitude_control_torque;
}

// Обновляет все станции и суммирует воздействие их щитов
void Simulation::update_stations(double time_step, GravityFrame& gravity) {
    for (AsteroidWrite& asteroid : asteroid_list) {
        asteroid.body.clear_accumulators();
        asteroid.shield_affected = false;
    }

    auto& world = world_entities();
    for (auto [entity, orbit, address, motion, mass, assembly, resources, hull]
        : world.view<StationOrbit, Location, Kinematics, RigidBody, AssemblyMass, AssemblyResources, Hull>()) {
        const auto* local = std::get_if<InSystem>(&address.value);
        if (!local) continue;
        OrbitMotion station{
            WorldRegistry::body<false>(motion, mass), local->system, world.identity_of(orbit.parent),
            orbit.target_orbit, orbit.telemetry, orbit.stationkeeping_enabled, resources.totals.fuel,
            hull.width, assembly.center,
            *models().try_get<OrbitControlDefinition>(world.get<PrototypeRef>(entity).id)
        };
        station.telemetry = {};
        station.body.clear_accumulators();
        const auto* health = world.try_get<Health>(entity);
        if (health && health->hit_points <= 0) continue;
        apply_stationkeeping(station, time_step);
        apply_station_attitude_control(station, time_step);
    }

    for (const auto& station : std::as_const(station_list)) {
        if (station.shield_radius <= 0) continue;
        if (!station.operational()) continue;
        const Vec2 shield_center = station.structural_origin();
        auto body = WorldRegistry::body<false>(world, world.resolve(station.id));

        for (AsteroidWrite& asteroid : asteroid_list) {
            if (!asteroid.alive
                || asteroid.current_system_id != station.current_system_id) {
                continue;
            }

            const Vec2 offset = asteroid.body.position - shield_center;
            const double distance = offset.length();

            if (distance >= station.shield_radius || distance <= 1e-6) {
                continue;
            }

            if (asteroid.motion == AsteroidMotion::Static) {
                asteroid.motion = AsteroidMotion::Gravitating;
            }

            const Vec2 normal = offset / distance;
            const Vec2 relative_velocity = asteroid.body.velocity
                - station.body.velocity;
            const double penetration = 1.0 - distance / station.shield_radius;
            const double inward_speed = std::min(
                0.0,
                dot(relative_velocity, normal)
            );
            const Vec2 acceleration = limited(
                normal * (20.0 * penetration - inward_speed * 0.35),
                15.0
            );
            const Vec2 force = acceleration * asteroid.body.mass;

            asteroid.body.apply_force(force);
            asteroid.shield_affected = true;
            body.apply_force_at_point(-force, asteroid.body.position);
        }
    }

    for (auto [entity, orbit, address, motion, mass, previous]
        : world.view<StationOrbit, Location, Kinematics, RigidBody, PreviousTransform>()) {
        const auto* local = std::get_if<InSystem>(&address.value);
        if (!local) continue;
        gravity.integrate(WorldRegistry::body<false>(motion, mass), previous, local->system);
        const auto burned = (orbit.telemetry.attitude_control_mass_flow + orbit.telemetry.stationkeeping_mass_flow)
            * time_step;
        if (burned > 0) {
            const auto fuel = world.get<AssemblyResources>(entity).totals.fuel;
            set_assembly_fuel(world, entity, std::max(0.0, fuel - burned));
        }
    }
}

} // namespace sim
