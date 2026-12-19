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
    update_isolated_coast_owners(time_step);

    // Обновляем каждый корабль в его собственной системе
    for (Spacecraft& ship : spacecraft_list) {
        if (!step_isolated_coast(ship, time_step)) update_spacecraft(ship, time_step, controls);
    }
}

// Обновляет один корабль
void Simulation::update_spacecraft(
    Spacecraft& ship,
    double time_step,
    const ControlState& controls
) {
    if (ship.docked()) {
        // У пристыкованного корабля двигатели всегда выключены
        for (Engine& engine : ship.engines) {
            engine.active = false;
            engine.actual_thrust = 0.0;
            engine.reversing = false;
        }

        return;
    }

    if (ship.warp_drive.state == WarpState::Transit) {
        for (Engine& engine : ship.engines) {
            engine.active = false;
            engine.actual_thrust = 0.0;
            engine.reversing = false;
        }

        ship.previous_position = ship.body.position;
        ship.body.clear_accumulators();
        update_spacecraft_timers(ship, time_step);
        return;
    }

    // Обновляем массу и очищаем силы прошлого шага
    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();
    ship.body.clear_accumulators();

    // Собираем управляющие силы и поворачиваем башни
    const auto assist = civilian_acceleration.find(ship.id);
    if (assist == civilian_acceleration.end() || ship.docking_assist) {
        configure_engine_controls(ship, time_step, controls);
        apply_docking_assist(ship);
        apply_engine_forces(ship, time_step);
    } else {
        configure_engine_controls(ship, time_step, {});
        double thrust = 0.0;
        double flow = 0.0;
        for (auto& engine : ship.engines) {
            thrust += engine.maximum_thrust;
            flow += engine.mass_flow_at_full_thrust();
        }
        if (thrust > 0.0 && flow > 0.0 && time_step > 0.0) {
            const auto force = limited(assist->second.first * ship.body.mass, thrust);
            const auto requested = flow * (force.length() / thrust) * time_step;
            const auto fuel = std::min(requested, std::max(0.0, ship.fuel_mass - assist->second.second));
            if (requested > 0.0) ship.body.apply_force(force * (fuel / requested));
            ship.fuel_mass -= fuel;
        }
    }
    update_turrets(time_step, ship);

    // Считаем гравитацию в начале и конце шага
    const sim::Vec2 gravity_before = gravity_acceleration_for_system_at_time(
        ship.current_system_id,
        ship.body.position,
        simulation_time
    );
    const sim::Vec2 predicted = predicted_position(ship.body, time_step, gravity_before);
    const sim::Vec2 gravity_after = gravity_acceleration_for_system_at_time(
        ship.current_system_id,
        predicted,
        simulation_time + time_step
    );

    if (ship.id == active_spacecraft_id) {
        update_active_telemetry(ship, gravity_before);
    }

    // Сохраняем положение и интегрируем движение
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
    const bool controlled = ship.id == active_spacecraft_id
        && ship.alive()
        && !ship.warp_drive.active();

    // Переводим команды игрока в состояния двигателей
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

        // После отпускания клавиш сопло возвращается в центр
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

    // Сначала узнаем общий запрос топлива
    for (const Engine& engine : ship.engines) {
        if (engine.active) {
            requested_flow += engine.mass_flow_at_full_thrust()
                * (engine.reversing ? engine.reverse_thrust_factor : 1.0);
        }
    }

    // При нехватке топлива одинаково уменьшаем тягу всех двигателей
    const double thrust_scale = requested_flow > 0.0 && ship.fuel_mass > 0.0
        ? std::min(1.0, ship.fuel_mass / (requested_flow * time_step))
        : 0.0;

    // Прикладываем тягу в реальных точках установки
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

    // Списываем топливо после расчета фактической тяги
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
    // Складываем тягу двигателей и гравитацию
    ship_telemetry.net_force = ship.body.accumulated_force
        + gravity_before * ship.body.mass;
    ship_telemetry.net_torque = ship.body.accumulated_torque;
    ship_telemetry.acceleration = ship_telemetry.net_force / ship.body.mass;
    ship_telemetry.angular_acceleration = ship_telemetry.net_torque
        / ship.body.inertia;
    if (ship.current_system_id == solar_system_id) {
        ship_telemetry.saturn_acceleration = gravity_acceleration_from_body_at_time(
            solar_system_id,
            saturn_body_id,
            ship.body.position,
            simulation_time
        );
        ship_telemetry.pan_acceleration = gravity_acceleration_from_body_at_time(
            solar_system_id,
            pan_body_id,
            ship.body.position,
            simulation_time
        );
    }

    // Сравниваем скорость с локальной круговой орбитой
    const sim::Vec2 circular_velocity = circular_orbit_velocity_for_system_at(
        ship.current_system_id,
        ship.body.position
    );
    ship_telemetry.circular_speed = circular_velocity.length();
    ship_telemetry.circular_velocity_error = (
        ship.body.velocity - circular_velocity
    ).length();

    // Группируем тягу для панели диагностики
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

    // Отдельно обновляем перезарядку каждой башни
    for (GunTurret& turret : ship.turrets) {
        turret.muzzle_flash_timer = std::max(
            0.0,
            turret.muzzle_flash_timer - time_step
        );
        turret.reload_timer = std::max(0.0, turret.reload_timer - time_step);
    }
}

} // namespace sim
