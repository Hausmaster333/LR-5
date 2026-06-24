#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace sim {

// Проверяет совместимость порта и корабля
static bool dock_compatible(DockClass required, DockClass offered) {
    if (required == DockClass::Small) {
        return true;
    }

    if (required == DockClass::Medium) {
        return offered != DockClass::Small;
    }

    return offered == DockClass::Heavy;
}

// Фиксирует корабли в портах
void Simulation::resolve_docking_assists() {
    for (Spacecraft& ship : spacecraft_list) {
        if (!ship.docking_assist_port || ship.docked()) {
            continue;
        }

        const DockingSolution solution = docking_solution_for(ship);

        if (solution.has_port && solution.can_dock) {
            latch_spacecraft(ship, solution.port_id);
        }
    }
}

// Ведет корабль в доковый коридор
void Simulation::apply_docking_assist(Spacecraft& ship) {
    if (!ship.docking_assist_port
        || *ship.docking_assist_port >= station_state.ports.size()) {
        return;
    }

    const DockingPort& port = station_state.ports[*ship.docking_assist_port];

    if ((port.occupied_ship && *port.occupied_ship != ship.id)
        || docking_port_reserved_by_other(port.id, ship.id)) {
        ship.docking_assist_port.reset();
        return;
    }

    const sim::Vec2 port_position = station_state.world_point(port.local_position);
    const sim::Vec2 normal = station_state.world_direction(port.outward_normal);
    const sim::Vec2 stern_offset = ship.stern_point() - port_position;
    const double orientation_error = std::abs(sim::normalize_angle(
        ship.body.angle - angle_of(normal)
    ));
    const double relative_angular_speed = std::abs(
        ship.body.angular_velocity - station_state.body.angular_velocity
    );
    const double maximum_collider_radius = std::accumulate(
        ship.colliders.begin(),
        ship.colliders.end(),
        0.0,
        [](double result, const CircleCollider& collider) {
            return std::max(result, collider.radius);
        }
    );
    const double lateral_clearance = std::max(
        0.0,
        port.corridor_half_width - maximum_collider_radius
    );
    const bool aligned_for_corridor = orientation_error <= 8.0
        * constants::pi / 180.0
        && relative_angular_speed <= 5.0 * constants::pi / 180.0
        && std::abs(cross(normal, stern_offset)) <= lateral_clearance;
    const double staging_distance = std::min(
        150.0,
        port.corridor_length * 0.5
    );
    const sim::Vec2 target_stern = port_position
        + normal * (aligned_for_corridor ? 0.0 : staging_distance);
    const sim::Vec2 target_position = target_stern + normal * (ship.length * 0.5);
    const sim::Vec2 target_velocity = station_point_velocity(target_position);
    const double maximum_acceleration = ship.spacecraft_class
        == SpacecraftClass::HeavyBattleship
        ? 1.5
        : ship.spacecraft_class == SpacecraftClass::MediumCruiser ? 2.5 : 4.0;
    const sim::Vec2 acceleration = limited(
        (target_position - ship.body.position) * 0.12
            + (target_velocity - ship.body.velocity) * 0.85,
        maximum_acceleration
    );

    ship.body.apply_force(acceleration * ship.body.mass);

    const double relative_angular_velocity = ship.body.angular_velocity
        - station_state.body.angular_velocity;
    const double angular_acceleration = clamp(
        sim::normalize_angle(angle_of(normal) - ship.body.angle) * 1.8
            - relative_angular_velocity * 1.2,
        -0.35,
        0.35
    );

    ship.body.accumulated_torque += angular_acceleration * ship.body.inertia;
}

// Пересчитывает массу и инерцию комплекса
void Simulation::update_station_composite_properties(bool preserve_center_of_mass) {
    const sim::Vec2 old_structural_origin = station_state.structural_origin();
    const double base_mass = station_state.base_mass();
    double total_mass = base_mass;
    sim::Vec2 weighted_offset;

    for (const Spacecraft& ship : spacecraft_list) {
        if (!ship.docked() || !ship.docked_port) {
            continue;
        }

        const DockingPort& port = station_state.ports[*ship.docked_port];
        const sim::Vec2 local_ship_center = port.local_position
            + port.outward_normal.normalized() * (ship.length * 0.5);

        total_mass += ship.total_mass();
        weighted_offset += local_ship_center * ship.total_mass();
    }

    const sim::Vec2 new_offset = total_mass > 0.0
        ? weighted_offset / total_mass
        : sim::Vec2{};
    double total_inertia = base_mass * (
        station_state.width * station_state.width
        + station_state.height * station_state.height
    ) / 12.0;
    total_inertia += base_mass * new_offset.length_squared();

    for (const Spacecraft& ship : spacecraft_list) {
        if (!ship.docked() || !ship.docked_port) {
            continue;
        }

        const DockingPort& port = station_state.ports[*ship.docked_port];
        const sim::Vec2 local_ship_center = port.local_position
            + port.outward_normal.normalized() * (ship.length * 0.5);
        const sim::Vec2 relative = local_ship_center - new_offset;

        total_inertia += ship.moment_of_inertia()
            + ship.total_mass() * relative.length_squared();
    }

    station_state.center_of_mass_offset = new_offset;
    station_state.body.mass = total_mass;
    station_state.body.inertia = std::max(1.0, total_inertia);

    if (!preserve_center_of_mass) {
        station_state.body.position = old_structural_origin
            + sim::rotated(new_offset, station_state.body.angle);
    }
}

// Синхронизирует корабли со станцией
void Simulation::update_docked_ships() {
    for (Spacecraft& ship : spacecraft_list) {
        if (!ship.docked() || !ship.docked_port) {
            continue;
        }

        const DockingPort& port = station_state.ports[*ship.docked_port];
        const sim::Vec2 normal = station_state.world_direction(port.outward_normal);
        const sim::Vec2 port_position = station_state.world_point(port.local_position);

        ship.body.angle = angle_of(normal);
        ship.body.position = port_position + normal * (ship.length * 0.5);
        ship.previous_position = ship.body.position;
        ship.body.velocity = station_point_velocity(ship.body.position);
        ship.body.angular_velocity = station_state.body.angular_velocity;
        ship.body.mass = ship.total_mass();
        ship.body.inertia = ship.moment_of_inertia();
    }
}

// Проверяет попадание круга в доковый коридор
bool Simulation::collider_in_docking_corridor(
    const Spacecraft& ship,
    const CircleCollider& collider,
    const sim::Vec2& world_center
) const {
    const DockClass required_class = required_dock_class(ship);

    for (const DockingPort& port : station_state.ports) {
        const bool compatible = dock_compatible(required_class, port.dock_class)
            && ship.length <= port.maximum_ship_length;
        const bool occupied_by_other = port.occupied_ship
            && *port.occupied_ship != ship.id;

        if (!compatible || occupied_by_other) {
            continue;
        }

        const sim::Vec2 port_position = station_state.world_point(port.local_position);
        const sim::Vec2 normal = station_state.world_direction(port.outward_normal);
        const sim::Vec2 offset = world_center - port_position;
        const double axial_distance = dot(offset, normal);
        const double lateral_distance = std::abs(cross(normal, offset));

        if (axial_distance >= -5.0
            && axial_distance <= port.corridor_length
            && lateral_distance + collider.radius <= port.corridor_half_width) {
            return true;
        }
    }

    return false;
}

// Определяет класс дока для корабля
DockClass Simulation::required_dock_class(const Spacecraft& ship) const {
    if (ship.length <= 80.0) {
        return DockClass::Small;
    }

    if (ship.length <= 250.0) {
        return DockClass::Medium;
    }

    return DockClass::Heavy;
}

// Возвращает состояние стыковки
DockingSolution Simulation::docking_solution() const {
    return docking_solution_for(active_spacecraft());
}

// Проверяет резервирование порта
bool Simulation::docking_port_reserved_by_other(
    std::size_t port_id,
    std::uint32_t ship_id
) const {
    return std::any_of(
        spacecraft_list.begin(),
        spacecraft_list.end(),
        [port_id, ship_id](const Spacecraft& candidate) {
            return candidate.id != ship_id
                && candidate.docking_assist_port == port_id;
        }
    );
}

// Проверяет ближайший подходящий порт
DockingSolution Simulation::docking_solution_for(const Spacecraft& ship) const {
    DockingSolution best;
    double best_distance = std::numeric_limits<double>::max();
    const DockClass required = required_dock_class(ship);

    for (const DockingPort& port : station_state.ports) {
        if (ship.docking_assist_port && port.id != *ship.docking_assist_port) {
            continue;
        }

        const bool compatible = dock_compatible(required, port.dock_class)
            && ship.length <= port.maximum_ship_length;
        const bool occupied_by_other = port.occupied_ship
            && *port.occupied_ship != ship.id;
        const bool reserved_by_other = docking_port_reserved_by_other(
            port.id,
            ship.id
        );
        const bool available = !occupied_by_other && !reserved_by_other;

        if (!compatible || !available) {
            continue;
        }

        const sim::Vec2 port_position = station_state.world_point(port.local_position);
        const sim::Vec2 normal = station_state.world_direction(port.outward_normal);
        const double distance = (ship.stern_point() - port_position).length();

        if (distance >= best_distance) {
            continue;
        }

        best_distance = distance;
        best.has_port = true;
        best.port_id = port.id;
        best.distance = distance;
        const sim::Vec2 stern_velocity = point_velocity(ship.body, ship.stern_point());
        best.relative_speed = (
            stern_velocity - station_point_velocity(port_position)
        ).length();
        best.relative_angular_speed = std::abs(
            ship.body.angular_velocity - station_state.body.angular_velocity
        );
        best.orientation_error = std::abs(sim::normalize_angle(
            ship.body.angle - angle_of(normal)
        ));
        best.can_dock = distance <= 25.0
            && best.relative_speed <= 5.0
            && best.relative_angular_speed <= 2.0 * constants::pi / 180.0
            && best.orientation_error <= 12.0 * constants::pi / 180.0;
    }

    return best;
}

// Переключает стыковку и мягкий захват
DockingResult Simulation::try_toggle_docking() {
    Spacecraft& ship = active_spacecraft();

    if (!ship.alive()) {
        return {false, false, "Разрушенный корабль не может стыковаться"};
    }

    if (ship.docked()) {
        if (!ship.docked_port || *ship.docked_port >= station_state.ports.size()) {
            return {false, true, "Некорректное состояние стыковки"};
        }

        DockingPort& port = station_state.ports[*ship.docked_port];
        unlatch_spacecraft(ship, port);
        return {true, false, {}};
    }

    if (ship.docking_assist_port) {
        ship.docking_assist_port.reset();
        return {true, false, "Мягкий захват отключён", false};
    }

    const DockingSolution solution = docking_solution_for(ship);

    if (!solution.has_port) {
        return {false, false, "Нет совместимого свободного порта"};
    }

    if (solution.can_dock) {
        latch_spacecraft(ship, solution.port_id);
        return {true, true, {}};
    }

    if (solution.distance <= 250.0
        && solution.relative_speed <= 25.0
        && solution.relative_angular_speed <= 20.0 * constants::pi / 180.0
        && solution.orientation_error <= 75.0 * constants::pi / 180.0) {
        ship.docking_assist_port = solution.port_id;
        return {true, false, "Мягкий захват включён — отпустите управление", true};
    }

    return {
        false,
        false,
        "Войдите кормой в коридор: до 250 м, 25 м/с, 20°/с и 75°"
    };
}

// Присоединяет корабль к станции
void Simulation::latch_spacecraft(Spacecraft& ship, std::size_t port_id) {
    if (port_id >= station_state.ports.size()) {
        return;
    }

    DockingPort& port = station_state.ports[port_id];
    const double station_mass = station_state.body.mass;
    const double ship_mass = ship.total_mass();
    const double total_mass = station_mass + ship_mass;
    const sim::Vec2 new_center = (
        station_state.body.position * station_mass
        + ship.body.position * ship_mass
    ) / total_mass;
    const sim::Vec2 new_velocity = (
        station_state.body.velocity * station_mass
        + ship.body.velocity * ship_mass
    ) / total_mass;
    const double angular_momentum = station_state.body.inertia
        * station_state.body.angular_velocity
        + cross(
            station_state.body.position - new_center,
            station_state.body.velocity * station_mass
        )
        + ship.body.inertia * ship.body.angular_velocity
        + cross(
            ship.body.position - new_center,
            ship.body.velocity * ship_mass
        );

    port.occupied_ship = ship.id;
    ship.docked_port = port_id;
    ship.docking_assist_port.reset();
    station_state.body.position = new_center;
    station_state.body.velocity = new_velocity;
    update_station_composite_properties(true);
    station_state.body.angular_velocity = angular_momentum
        / station_state.body.inertia;
    update_docked_ships();
}

// Отстыковывает корабль от станции
void Simulation::unlatch_spacecraft(Spacecraft& ship, DockingPort& port) {
    const double total_mass = station_state.body.mass;
    const double ship_mass = ship.total_mass();
    const double remaining_mass = total_mass - ship_mass;
    const double common_angular_velocity = station_state.body.angular_velocity;
    const sim::Vec2 structural_origin = station_state.structural_origin();
    const sim::Vec2 ship_position = ship.body.position;
    const sim::Vec2 ship_velocity = station_point_velocity(ship_position);
    const sim::Vec2 remaining_velocity = (
        station_state.body.velocity * total_mass - ship_velocity * ship_mass
    ) / remaining_mass;
    const sim::Vec2 normal = station_state.world_direction(port.outward_normal);

    port.occupied_ship.reset();
    ship.docked_port.reset();
    ship.docking_assist_port.reset();

    // Обе части сохраняют общую угловую скорость
    update_station_composite_properties(true);
    station_state.body.position = structural_origin + sim::rotated(
        station_state.center_of_mass_offset,
        station_state.body.angle
    );
    station_state.body.velocity = remaining_velocity;
    station_state.body.angular_velocity = common_angular_velocity;
    ship.body.angular_velocity = common_angular_velocity;

    const double separation_impulse = 1.0 / (
        1.0 / ship_mass + 1.0 / station_state.body.mass
    );
    const sim::Vec2 impulse = normal * separation_impulse;

    ship.body.velocity = ship_velocity + impulse / ship_mass;
    station_state.body.velocity -= impulse / station_state.body.mass;
    station_state.body.angular_velocity -= cross(
        ship_position - station_state.body.position,
        impulse
    ) / station_state.body.inertia;
    ship.body.position += normal * 2.0;
    update_docked_ships();
}

} // namespace sim
