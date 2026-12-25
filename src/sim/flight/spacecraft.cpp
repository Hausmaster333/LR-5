#include "sim/simulation.hpp"
#include "../physics/gravity_frame.hpp"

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
void Simulation::update_spacecrafts(double time_step, const ControlState& controls, GravityFrame& gravity) {
    ship_telemetry = {};
    update_isolated_coast_owners(time_step);

    auto& world = world_entities();
    // Обновляем только носители башен. Положение для наведения берём до интеграции.
    for (auto [entity, units, location] : world.view<ModuleIndex<TurretAim>, Location>()) {
        if (std::holds_alternative<Docked>(location.value)) continue;
        auto ship = weapon_platform(world, entity);
        if (!ship) continue;
        if (!std::holds_alternative<InTransit>(location.value) && ship->weapon_models.railgun_series) {
            update_turrets(time_step, *ship);
        }
        update_turret_timers(*ship, time_step);
    }
    for (auto [entity, ballistic, address, motion, mass, previous]
        : world.view<BallisticMotion, Location, Kinematics, RigidBody, PreviousTransform>()) {
        if (const auto* local = std::get_if<InSystem>(&address.value)) {
            gravity.integrate(WorldRegistry::body<false>(motion, mass), previous, local->system);
        }
    }
    for (auto [entity, identity, location, motion, mass, previous, equipment, control]
        : world.view<Identity, Location, Kinematics, RigidBody, PreviousTransform, Propulsion, FlightControl>()) {
        const auto* local = std::get_if<InSystem>(&location.value);
        auto body = WorldRegistry::body<false>(motion, mass);
        previous.angle = motion.angle;
        equipment.assisted_throttle = {};
        const bool transit = std::holds_alternative<InTransit>(location.value);
        if (transit || std::holds_alternative<Docked>(location.value)) {
            // Положение задаёт переход или порт. Для остановки тяги не нужен весь манёвр.
            if (transit) {
                previous.position = motion.position;
                body.clear_accumulators();
            }
            if (equipment.engine_work) {
                for (auto engine : equipment.engines) {
                    auto& drive = world.get<EngineThrust>(engine);
                    drive.active = false;
                    drive.actual_thrust = 0.0;
                    drive.reversing = false;
                }
                equipment.engine_work = false;
            }
            continue;
        }
        if (local && coast_owners.contains(identity.id)) {
            step_isolated_coast(local->system, body, previous, time_step);
        } else if (local && identity.id != active_spacecraft_id && !equipment.engine_work
            && !control.docking_assist && !civilian_acceleration.contains(identity.id)) {
            body.clear_accumulators();
            gravity.free_flight(motion, mass, previous, local->system);
        } else {
            gravity.flush();
            const auto* warp = world.try_get<WarpExecution>(entity);
            Maneuver ship{
                identity.id, {location, world}, body, previous.position, world.get<Health>(entity),
                world.get<Hull>(entity), world.get<AssemblyMass>(entity), world.get<AssemblyResources>(entity).totals.fuel,
                {world, entity}, warp ? warp->state : WarpState::Idle, control.docking_assist,
                {world, equipment.engines}, equipment.engine_work, equipment.assisted_throttle
            };
            update_spacecraft(ship, time_step, controls);
        }
    }
    gravity.flush();
    for (auto [entity, units, location] : world.view<ModuleIndex<MissileLauncher>, Location>()) {
        if (std::holds_alternative<Docked>(location.value)) continue;
        for (auto unit : units.entities) {
            auto& timer = world.get<MissileLauncher>(unit).remaining;
            timer = std::max(0.0, timer - time_step);
        }
    }
    for (auto [entity, control, location] : world.view<WeaponsControl, Location>()) {
        if (control.weapon_cooldown > 0 && !std::holds_alternative<Docked>(location.value)) {
            control.weapon_cooldown = std::max(0.0, control.weapon_cooldown - time_step);
        }
    }
}

// Обновляет один корабль
void Simulation::update_spacecraft(
    Maneuver& ship,
    double time_step,
    const ControlState& controls
) {
    // Интегратор использует массу на начало шага.
    double burned = 0;
    ship.body.clear_accumulators();

    // Собираем управляющие силы и поворачиваем башни
    const auto assist = civilian_acceleration.find(ship.id);
    if (ship.docking_assist) {
        configure_engine_controls(ship, time_step, {});
        apply_engine_forces(ship, time_step);
        burned = apply_docking_assist(ship, time_step);
    } else if (assist == civilian_acceleration.end() && (ship.id == active_spacecraft_id || ship.engine_work)) {
        configure_engine_controls(ship, time_step, controls);
        burned = apply_engine_forces(ship, time_step);
    } else if (assist != civilian_acceleration.end()) {
        configure_engine_controls(ship, time_step, {});
        double thrust = 0.0;
        double flow = 0.0;
        for (auto engine : ship.engines) {
            thrust += engine.maximum_thrust;
            flow += engine.mass_flow_at_full_thrust();
        }
        if (thrust > 0.0 && flow > 0.0 && time_step > 0.0) {
            const auto force = limited(assist->second.first * ship.body.mass, thrust);
            const auto requested = flow * (force.length() / thrust) * time_step;
            burned = std::min(requested, std::max(0.0, ship.fuel_mass - assist->second.second));
            if (requested > 0.0) {
                const auto applied = force * (burned / requested);
                ship.body.apply_force(applied);
                ship.assisted_throttle = applied / thrust;
            }
        }
    }

    // Считаем гравитацию в начале и конце шага
    const sim::Vec2 gravity_before = gravity_acceleration_for_system_at_time(
        ship.current_system_id,
        ship.body.position,
        clock.time()
    );
    const sim::Vec2 predicted = predicted_position(ship.body, time_step, gravity_before);
    const sim::Vec2 gravity_after = gravity_acceleration_for_system_at_time(
        ship.current_system_id,
        predicted,
        clock.time() + time_step
    );

    if (ship.id == active_spacecraft_id) {
        update_active_telemetry(ship, gravity_before);
    }

    // Сохраняем положение и интегрируем движение
    ship.previous_position = ship.body.position;
    ship.body.integrate_velocity_verlet(time_step, gravity_before, gravity_after);
    if (burned > 0) ship.assembly.set_fuel(std::max(0.0, ship.fuel_mass - burned));

}

// Настраивает управление двигателями
void Simulation::configure_engine_controls(
    Maneuver& ship,
    double time_step,
    const ControlState& controls
) {
    const bool controlled = ship.id == active_spacecraft_id
        && ship.health.hit_points > 0
        && ship.warp_state == WarpState::Idle;

    ship.engine_work = false;
    // Переводим команды игрока в состояния двигателей
    for (auto engine : ship.engines) {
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
        if (!engine.active) engine.actual_thrust = 0.0;
        ship.engine_work |= engine.active;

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
        ship.engine_work |= engine.gimbal_angle != 0;
    }
}

// Прикладывает тягу и расходует топливо
double Simulation::apply_engine_forces(Maneuver& ship, double time_step) {
    double requested_flow = 0.0;

    // Сначала узнаем общий запрос топлива
    for (auto engine : ship.engines) {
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
    for (auto engine : ship.engines) {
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
            + engine.mounting_angle + engine.gimbal_angle;
        const sim::Vec2 force = sim::rotated({engine.actual_thrust, 0.0}, force_angle);
        const auto application_point = ship.world_point(engine.local_position);

        ship.body.apply_force_at_point(force, application_point);
    }

    // Списываем топливо после расчета фактической тяги
    return requested_flow * thrust_scale * time_step;
}

// Обновляет телеметрию корабля
void Simulation::update_active_telemetry(
    Maneuver& ship,
    const sim::Vec2& gravity_before
) {
    // Складываем тягу двигателей и гравитацию
    ship_telemetry.ship_id = ship.id;
    ship_telemetry.system_id = ship.current_system_id;
    ship_telemetry.sample_time = clock.time();
    ship_telemetry.gravity_acceleration = gravity_before;
    ship_telemetry.net_force = ship.body.accumulated_force
        + gravity_before * ship.body.mass;
    ship_telemetry.net_torque = ship.body.accumulated_torque;
    ship_telemetry.acceleration = ship_telemetry.net_force / ship.body.mass;
    ship_telemetry.angular_acceleration = ship_telemetry.net_torque
        / ship.body.inertia;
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
    for (auto engine : ship.engines) {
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
void Simulation::update_turret_timers(WeaponPlatform& ship, double time_step) {
    // Отдельно обновляем перезарядку каждой башни
    for (auto turret : ship.turrets) {
        turret.muzzle_flash_timer = std::max(
            0.0,
            turret.muzzle_flash_timer - time_step
        );
        turret.reload_timer = std::max(0.0, turret.reload_timer - time_step);
    }
}

} // namespace sim
