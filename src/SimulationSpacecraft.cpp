#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

// Плавно приближает значение к цели
static double approach(double value, double target, double maximum_delta) {
    if (value < target) {
        return std::min(value + maximum_delta, target);
    }

    if (value > target) {
        return std::max(value - maximum_delta, target);
    }

    return target;
}

// Обновляет все корабли
void Simulation::update_spacecrafts(double time_step, const ControlState& controls) {
    ship_telemetry = {};

    for (Spacecraft& ship : spacecraft_list) {
        update_spacecraft(ship, time_step, controls);
    }
}

// Обновляет один корабль
void Simulation::update_spacecraft(
    Spacecraft& ship,
    double time_step,
    const ControlState& controls
) {
    if (ship.docked()) {
        for (Engine& engine : ship.engines) {
            engine.active = false;
            engine.actual_thrust = 0.0;
            engine.reversing = false;
        }

        return;
    }

    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();
    ship.body.clear_accumulators();

    configure_engine_controls(ship, time_step, controls);
    apply_docking_assist(ship);
    apply_engine_forces(ship, time_step);
    update_turrets(time_step, ship);

    const sim::Vec2 gravity_before = gravity_acceleration_at_time(
        ship.body.position,
        simulation_time,
        true,
        true
    );
    const sim::Vec2 predicted = predicted_position(ship.body, time_step, gravity_before);
    const sim::Vec2 gravity_after = gravity_acceleration_at_time(
        predicted,
        simulation_time + time_step,
        true,
        true
    );

    if (ship.id == active_spacecraft_id) {
        update_active_telemetry(ship, gravity_before);
    }

    ship.previous_position = ship.body.position;
    ship.body.integrate_velocity_verlet(time_step, gravity_before, gravity_after);

    update_spacecraft_timers(ship, time_step);
}

// Настраивает управление двигателями
void Simulation::configure_engine_controls(
    Spacecraft& ship,
    double time_step,
    const ControlState& controls
) {
    const bool controlled = ship.id == active_spacecraft_id && ship.alive();

    for (Engine& engine : ship.engines) {
        bool forward_command = false;

        if (engine.role == EngineRole::Main) {
            forward_command = controls.central_engine;
        } else if (engine.role == EngineRole::Left) {
            forward_command = controls.left_engine;
        } else if (engine.role == EngineRole::Right) {
            forward_command = controls.right_engine;
        }

        engine.reversing = controlled
            && controls.retro_engine
            && engine.reverse_capable;
        engine.active = controlled && (engine.reversing || forward_command);

        if (engine.maximum_gimbal <= 0.0) {
            continue;
        }

        double target = 0.0;

        if (controlled && controls.gimbal_left != controls.gimbal_right) {
            target = controls.gimbal_left
                ? engine.maximum_gimbal
                : -engine.maximum_gimbal;
        }

        const double gimbal_speed = (target == 0.0 ? 60.0 : 45.0)
            * constants::pi / 180.0;
        engine.gimbal_angle = approach(
            engine.gimbal_angle,
            target,
            gimbal_speed * time_step
        );
    }
}

// Прикладывает тягу и расходует топливо
void Simulation::apply_engine_forces(Spacecraft& ship, double time_step) {
    double requested_flow = 0.0;

    for (const Engine& engine : ship.engines) {
        if (engine.active) {
            requested_flow += engine.mass_flow_at_full_thrust()
                * (engine.reversing ? engine.reverse_thrust_factor : 1.0);
        }
    }

    const double thrust_scale = requested_flow > 0.0 && ship.fuel_mass > 0.0
        ? std::min(1.0, ship.fuel_mass / (requested_flow * time_step))
        : 0.0;

    for (Engine& engine : ship.engines) {
        const double command_factor = engine.reversing
            ? engine.reverse_thrust_factor
            : 1.0;
        engine.actual_thrust = engine.active
            ? engine.maximum_thrust * command_factor * thrust_scale
            : 0.0;

        if (engine.actual_thrust <= 0.0) {
            continue;
        }

        const double force_angle = ship.body.angle
            + (engine.reversing ? constants::pi : 0.0)
            + engine.gimbal_angle;
        const sim::Vec2 force = sim::rotated({engine.actual_thrust, 0.0}, force_angle);
        const sim::Vec2 application_point = ship.body.position
            + sim::rotated(engine.local_position, ship.body.angle);

        ship.body.apply_force_at_point(force, application_point);
    }

    ship.fuel_mass = std::max(
        0.0,
        ship.fuel_mass - requested_flow * thrust_scale * time_step
    );
}

// Обновляет телеметрию корабля
void Simulation::update_active_telemetry(
    const Spacecraft& ship,
    const sim::Vec2& gravity_before
) {
    ship_telemetry.net_force = ship.body.accumulated_force
        + gravity_before * ship.body.mass;
    ship_telemetry.net_torque = ship.body.accumulated_torque;
    ship_telemetry.acceleration = ship_telemetry.net_force / ship.body.mass;
    ship_telemetry.angular_acceleration = ship_telemetry.net_torque
        / ship.body.inertia;
    ship_telemetry.saturn_acceleration = gravity_acceleration_at_time(
        ship.body.position,
        simulation_time,
        true,
        false
    );
    ship_telemetry.pan_acceleration = gravity_acceleration_at_time(
        ship.body.position,
        simulation_time,
        false,
        true
    );

    const sim::Vec2 circular_velocity = circular_orbit_velocity_at(ship.body.position);
    ship_telemetry.circular_speed = circular_velocity.length();
    ship_telemetry.circular_velocity_error = (
        ship.body.velocity - circular_velocity
    ).length();

    for (const Engine& engine : ship.engines) {
        if (engine.reversing) {
            ship_telemetry.retro_thrust += engine.actual_thrust;
        } else if (engine.role == EngineRole::Main) {
            ship_telemetry.central_thrust += engine.actual_thrust;
        } else if (engine.role == EngineRole::Left) {
            ship_telemetry.left_thrust += engine.actual_thrust;
        } else {
            ship_telemetry.right_thrust += engine.actual_thrust;
        }
    }
}

// Обновляет таймеры оружия
void Simulation::update_spacecraft_timers(Spacecraft& ship, double time_step) {
    ship.weapon_cooldown = std::max(0.0, ship.weapon_cooldown - time_step);

    for (GunTurret& turret : ship.turrets) {
        turret.muzzle_flash_timer = std::max(
            0.0,
            turret.muzzle_flash_timer - time_step
        );
        turret.reload_timer = std::max(0.0, turret.reload_timer - time_step);
    }
}

} // namespace sim
