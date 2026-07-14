#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

// Корректирует орбиту станции
void Simulation::apply_stationkeeping(double time_step) {
    // Проверяем текущее состояние орбиты
    RigidBody2D controlled_point = station_state.body;
    controlled_point.position = station_state.structural_origin();
    controlled_point.velocity = station_point_velocity(controlled_point.position);
    station_telemetry.orbit = orbital_elements_for_system(
        controlled_point,
        station_state.current_system_id
    );

    if (!station_state.stationkeeping_enabled || station_state.stationkeeping_fuel_mass <= 0.0) {
        station_telemetry.stationkeeping_state = StationkeepingState::Off;
        return;
    }

    // Внутри мертвой зоны коррекция не нужна
    const OrbitalElements& orbit = station_telemetry.orbit;
    const bool outside_deadband = std::abs(orbit.semi_major_axis - station_state.target_orbital_radius)
        > 250.0
        || orbit.eccentricity > 1.0e-5
        || std::abs(orbit.phase_error_distance) > 2000.0;

    if (!outside_deadband) {
        station_telemetry.stationkeeping_state = StationkeepingState::Idle;
        return;
    }

    // Строим целевые положение и скорость станции
    const double target_angle = pan_angle_at(simulation_time) + station_state.target_phase_offset;
    const sim::Vec2 relative_target_position = {
        station_state.target_orbital_radius * std::cos(target_angle),
        station_state.target_orbital_radius * std::sin(target_angle)
    };
    const sim::Vec2 target_position = saturn_position_at(simulation_time) + relative_target_position;
    const sim::Vec2 target_velocity = saturn_velocity_at(simulation_time) + sim::perpendicular(relative_target_position) * pan_angular_velocity;
    const sim::Vec2 radial = relative_target_position.normalized();
    const sim::Vec2 tangent = sim::perpendicular(radial);
    const sim::Vec2 position_error = target_position - controlled_point.position;
    const sim::Vec2 velocity_error = target_velocity - controlled_point.velocity;

    // Отдельно исправляем радиальную и касательную ошибки
    const double radial_command = dot(position_error, radial) * 2.0e-6 + dot(velocity_error, radial) * 2.0e-3;
    const double tangential_command = dot(position_error, tangent) * 1.0e-6 + dot(velocity_error, tangent) * 2.0e-3;
    const sim::Vec2 requested_acceleration = limited(
        radial * radial_command + tangent * tangential_command,
        0.005
    );

    // Ограничиваем тягу остатком топлива
    const sim::Vec2 requested_force = requested_acceleration * station_state.body.mass;
    const double requested_flow = requested_force.length() / (3'000.0 * constants::standard_gravity);
    const double available_scale = requested_flow > 0.0
        ? std::min(1.0, station_state.stationkeeping_fuel_mass / (requested_flow * time_step))
        : 0.0;

    station_telemetry.stationkeeping_force = requested_force * available_scale;
    station_telemetry.stationkeeping_mass_flow = requested_flow * available_scale;
    station_telemetry.stationkeeping_state = StationkeepingState::Correcting;
    station_state.body.apply_force(station_telemetry.stationkeeping_force);
    station_state.stationkeeping_fuel_mass = std::max(0.0, station_state.stationkeeping_fuel_mass - station_telemetry.stationkeeping_mass_flow * time_step
    );

    // Расход топлива смещает общий центр масс
    update_station_composite_properties(false);
}

// Обновляет движение станции
void Simulation::update_station(double time_step) {
    // Очищаем силы и диагностику прошлого шага
    station_telemetry = {};
    station_state.body.clear_accumulators();

    for (Asteroid& asteroid : asteroid_list) {
        asteroid.body.clear_accumulators();
        asteroid.shield_affected = false;
    }

    // Добавляем коррекцию орбиты и вращения
    apply_stationkeeping(time_step);
    apply_station_attitude_control(time_step);

    // Щит плавно выталкивает подвижные астероиды
    const sim::Vec2 shield_center = station_state.structural_origin();

    for (Asteroid& asteroid : asteroid_list) {
        if (!asteroid.alive
            || asteroid.current_system_id != station_state.current_system_id
        ) {
            continue;
        }

        const sim::Vec2 offset = asteroid.body.position - shield_center;
        const double distance = offset.length();

        if (distance >= station_state.shield_radius || distance <= 1e-6) {
            continue;
        }

        if (asteroid.motion == AsteroidMotion::Static) {
            asteroid.motion = AsteroidMotion::Gravitating;
        }

        const sim::Vec2 normal = offset / distance;
        const sim::Vec2 relative_velocity = asteroid.body.velocity - station_state.body.velocity;
        const double penetration = 1.0 - distance / station_state.shield_radius;
        const double inward_speed = std::min(0.0, dot(relative_velocity, normal));
        const sim::Vec2 acceleration = limited(
            normal * (20.0 * penetration - inward_speed * 0.35),
            15.0
        );
        const sim::Vec2 force = acceleration * asteroid.body.mass;

        // Реакцию щита прикладываем и к станции
        asteroid.body.apply_force(force);
        asteroid.shield_affected = true;
        station_state.body.apply_force_at_point(-force, asteroid.body.position);
    }

    // Считаем гравитацию в начале и конце шага
    station_state.previous_position = station_state.body.position;

    const sim::Vec2 gravity_before = gravity_acceleration_for_system_at_time(
        station_state.current_system_id,
        station_state.body.position,
        simulation_time
    );
    const sim::Vec2 predicted = predicted_position(station_state.body, time_step, gravity_before);
    const sim::Vec2 gravity_after = gravity_acceleration_for_system_at_time(
        station_state.current_system_id,
        predicted,
        simulation_time + time_step
    );

    station_state.body.integrate_velocity_verlet(
        time_step,
        gravity_before,
        gravity_after
    );
}

// Стабилизирует вращение станции
void Simulation::apply_station_attitude_control(double time_step) {
    if (station_state.stationkeeping_fuel_mass <= 0.0 || time_step <= 0.0) {
        return;
    }

    // Гасим отклонение угла и остаточное вращение
    const double angle_error = sim::normalize_angle(-station_state.body.angle);
    const double requested_angular_acceleration = clamp(
        angle_error * 2.0e-4 - station_state.body.angular_velocity * 2.0e-2,
        -constants::station_max_angular_acceleration,
        constants::station_max_angular_acceleration
    );

    if (std::abs(requested_angular_acceleration) <= 1e-12) {
        return;
    }

    // Переводим требуемый момент в эквивалентную тягу
    const double requested_torque = requested_angular_acceleration
        * station_state.body.inertia;
    const double effective_lever = station_state.width * 0.5;
    const double equivalent_thrust = std::abs(requested_torque) / effective_lever;
    const double requested_flow = equivalent_thrust / (
        constants::station_attitude_specific_impulse * constants::standard_gravity
    );
    const double available_scale = requested_flow > 0.0
        ? std::min(
            1.0,
            station_state.stationkeeping_fuel_mass / (requested_flow * time_step)
        )
        : 0.0;

    // При нехватке топлива уменьшаем управляющий момент
    station_telemetry.attitude_control_torque = requested_torque * available_scale;
    station_telemetry.attitude_control_mass_flow = requested_flow * available_scale;
    station_state.body.accumulated_torque += station_telemetry.attitude_control_torque;
    station_state.stationkeeping_fuel_mass = std::max(
        0.0,
        station_state.stationkeeping_fuel_mass
            - station_telemetry.attitude_control_mass_flow * time_step
    );

    // Расход топлива смещает общий центр масс
    update_station_composite_properties(false);
}

} // namespace sim
