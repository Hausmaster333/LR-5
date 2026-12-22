#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace sim {

static bool dock_compatible(DockClass required, DockClass offered) {
    if (required == DockClass::Small) {
        return true;
    }

    if (required == DockClass::Medium) {
        return offered != DockClass::Small;
    }

    return offered == DockClass::Heavy;
}

// Ищет порт станции по идентификатору порта (не по индексу массива)
static DockingPort* find_port_by_id(OrbitalStation& station, std::size_t port_id) {
    const auto iterator = std::find_if(
        station.ports.begin(),
        station.ports.end(),
        [port_id](const DockingPort& port) { return port.id == port_id; }
    );

    return iterator != station.ports.end() ? &*iterator : nullptr;
}

// Ищет порт станции по идентификатору порта (не по индексу массива)
// [[maybe_unused]]: const-перегрузка оставлена для симметрии API
[[maybe_unused]] static const DockingPort* find_port_by_id(
    const OrbitalStation& station,
    std::size_t port_id
) {
    const auto iterator = std::find_if(
        station.ports.begin(),
        station.ports.end(),
        [port_id](const DockingPort& port) { return port.id == port_id; }
    );

    return iterator != station.ports.end() ? &*iterator : nullptr;
}

// Фиксирует корабли, завершившие мягкий захват
void Simulation::resolve_docking_assists() {
    for (Spacecraft& ship : spacecraft_list) {
        if (!ship.docking_assist || ship.docked()) {
            continue;
        }

        const DockingSolution solution = docking_solution_for(ship, ship.docking_assist->station_id);

        if (solution.has_port && solution.can_dock) {
            latch_spacecraft(
                ship,
                {solution.station_id, solution.port_id}
            );
        }
    }
}

// Ведет корабль к выбранному порту
void Simulation::apply_docking_assist(Spacecraft& ship) {
    if (!ship.docking_assist) {
        return;
    }

    const DockingReference reference = *ship.docking_assist;
    OrbitalStation* station = find_station_mutable(reference.station_id);

    if (!station || !station_access_for_ship(ship.id, reference.station_id)
        || station->current_system_id != ship.current_system_id) {
        ship.docking_assist.reset();
        return;
    }

    // Порт ищем по идентификатору, а не по индексу массива
    const DockingPort* port = find_port_by_id(*station, reference.port_id);

    if (!port
        || (port->occupied_ship && *port->occupied_ship != ship.id)
        || docking_port_reserved_by_other(reference, ship.id)) {
        ship.docking_assist.reset();
        return;
    }

    const Vec2 port_position = station->world_point(port->local_position);
    const Vec2 normal = station->world_direction(port->outward_normal);
    const Vec2 stern_offset = ship.stern_point() - port_position;
    const double orientation_error = std::abs(normalize_angle(
        ship.body.angle - angle_of(normal)
    ));
    const double relative_angular_speed = std::abs(
        ship.body.angular_velocity - station->body.angular_velocity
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
        port->corridor_half_width - maximum_collider_radius
    );
    const bool aligned_for_corridor = orientation_error
        <= 8.0 * constants::pi / 180.0
        && relative_angular_speed <= 5.0 * constants::pi / 180.0
        && std::abs(cross(normal, stern_offset)) <= lateral_clearance;
    const double staging_distance = std::min(
        150.0,
        port->corridor_length * 0.5
    );
    const Vec2 target_stern = port_position
        + normal * (aligned_for_corridor ? 0.0 : staging_distance);
    const Vec2 target_position = target_stern + normal * (ship.length * 0.5);
    const Vec2 target_velocity = station_point_velocity(*station, target_position);
    const double maximum_acceleration = ship.spacecraft_class
        == SpacecraftClass::HeavyBattleship
        ? 1.5
        : ship.spacecraft_class == SpacecraftClass::MediumCruiser ? 2.5 : 4.0;
    const Vec2 acceleration = limited(
        (target_position - ship.body.position) * 0.12
            + (target_velocity - ship.body.velocity) * 0.85,
        maximum_acceleration
    );

    ship.body.apply_force(acceleration * ship.body.mass);

    const double relative_angular_velocity = ship.body.angular_velocity
        - station->body.angular_velocity;
    const double angular_acceleration = clamp(
        normalize_angle(angle_of(normal) - ship.body.angle) * 1.8
            - relative_angular_velocity * 1.2,
        -0.35,
        0.35
    );

    ship.body.accumulated_torque += angular_acceleration * ship.body.inertia;
}

// Пересчитывает массу и инерцию одной станции с пристыкованными кораблями
void Simulation::update_station_composite_properties(
    OrbitalStation& station,
    bool preserve_center_of_mass
) {
    const Vec2 old_structural_origin = station.structural_origin();
    const double base_mass = station.base_mass();
    double total_mass = base_mass;
    Vec2 weighted_offset;

    for (const Spacecraft& ship : spacecraft_list) {
        if (!ship.docking || ship.docking->station_id != station.id) {
            continue;
        }

        const DockingPort* port = find_port_by_id(station, ship.docking->port_id);

        if (!port) {
            continue;
        }

        const Vec2 local_ship_center = port->local_position
            + port->outward_normal.normalized() * (ship.length * 0.5);

        total_mass += ship.total_mass();
        weighted_offset += local_ship_center * ship.total_mass();
    }

    const Vec2 new_offset = total_mass > 0.0
        ? weighted_offset / total_mass
        : Vec2{};
    double total_inertia = base_mass * (
        station.width * station.width + station.height * station.height
    ) / 12.0;
    total_inertia += base_mass * new_offset.length_squared();

    for (const Spacecraft& ship : spacecraft_list) {
        if (!ship.docking || ship.docking->station_id != station.id) {
            continue;
        }

        const DockingPort* port = find_port_by_id(station, ship.docking->port_id);

        if (!port) {
            continue;
        }

        const Vec2 local_ship_center = port->local_position
            + port->outward_normal.normalized() * (ship.length * 0.5);
        const Vec2 relative = local_ship_center - new_offset;

        total_inertia += ship.moment_of_inertia()
            + ship.total_mass() * relative.length_squared();
    }

    station.center_of_mass_offset = new_offset;
    station.body.mass = total_mass;
    station.body.inertia = std::max(1.0, total_inertia);

    if (!preserve_center_of_mass) {
        station.body.position = old_structural_origin
            + rotated(new_offset, station.body.angle);
    }
}

void Simulation::cancel_docking_assist(std::uint32_t ship_id) {
    if (auto* ship = find_spacecraft_mutable(ship_id)) ship->docking_assist.reset();
}

std::optional<bool> Simulation::apply_station_service(std::uint32_t ship_id,
    std::uint32_t station_id, bool refuel, std::uint64_t amount) {
    auto* ship = find_spacecraft_mutable(ship_id);
    auto* station = find_station_mutable(station_id);
    if (!ship || !station || !ship->docking || ship->docking->station_id != station_id ||
        !station_access_for_ship(ship_id, station_id)) return {};

    auto& quantity = refuel ? ship->fuel_mass : ship->hit_points;
    const double maximum = refuel ? ship->maximum_fuel_mass : ship->maximum_hit_points;
    const double old_quantity = quantity;
    quantity = std::min(maximum, quantity + static_cast<double>(amount));
    if (refuel && quantity != old_quantity) {
        ship->update_mass_properties();
        const auto old_center = station->body.position;
        update_station_composite_properties(*station, false);
        station->body.velocity += perpendicular(station->body.position - old_center) *
            station->body.angular_velocity;
        update_docked_ships();
    }
    return quantity == maximum;
}

// Синхронизирует пристыкованные корабли с их станциями
void Simulation::update_docked_ships() {
    for (Spacecraft& ship : spacecraft_list) {
        if (!ship.docking) {
            continue;
        }

        OrbitalStation* station = find_station_mutable(ship.docking->station_id);
        const DockingPort* port = station
            ? find_port_by_id(*station, ship.docking->port_id)
            : nullptr;

        if (!port) {
            ship.docking.reset();
            if (ship_telemetry.ship_id == ship.id) ship_telemetry = {};
            continue;
        }

        const Vec2 normal = station->world_direction(port->outward_normal);
        const Vec2 port_position = station->world_point(port->local_position);

        ship.current_system_id = station->current_system_id;
        ship.body.angle = angle_of(normal);
        ship.body.position = port_position + normal * (ship.length * 0.5);
        ship.previous_position = ship.body.position;
        ship.body.velocity = station_point_velocity(*station, ship.body.position);
        ship.body.angular_velocity = station->body.angular_velocity;
        ship.update_mass_properties();
    }
}

// Проверяет попадание коллайдера в коридор конкретной станции
bool Simulation::collider_in_docking_corridor(
    const OrbitalStation& station,
    const Spacecraft& ship,
    const CircleCollider& collider,
    const Vec2& world_center
) const {

    for (const DockingPort& port : station.ports) {
        const bool compatible = fits_port(ship, port);
        const bool occupied_by_other = port.occupied_ship
            && *port.occupied_ship != ship.id;

        if (!compatible || occupied_by_other) {
            continue;
        }

        const Vec2 port_position = station.world_point(port.local_position);
        const Vec2 normal = station.world_direction(port.outward_normal);
        const Vec2 offset = world_center - port_position;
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

DockClass Simulation::required_dock_class(const Spacecraft& ship) const {
    if (ship.length <= 80.0) {
        return DockClass::Small;
    }

    if (ship.length <= 250.0) {
        return DockClass::Medium;
    }

    return DockClass::Heavy;
}

bool Simulation::fits_port(const Spacecraft& ship, const DockingPort& port) const {
    return ship.length <= port.maximum_ship_length &&
        dock_compatible(required_dock_class(ship), port.dock_class);
}

DockingSolution Simulation::docking_solution() const {
    return docking_solution_for(active_spacecraft());
}

bool Simulation::docking_port_reserved_by_other(
    const DockingReference& reference,
    std::uint32_t ship_id
) const {
    return std::any_of(
        spacecraft_list.begin(),
        spacecraft_list.end(),
        [&](const Spacecraft& candidate) {
            return candidate.id != ship_id
                && candidate.docking_assist == reference;
        }
    );
}

// Ищет ближайший свободный совместимый порт во всей системе корабля
DockingSolution Simulation::docking_solution_for(const Spacecraft& ship,
    std::optional<std::uint32_t> station_id) const {
    DockingSolution best;
    if (!ship.physically_present() || ship.warp_drive.active()) return best;
    double best_distance = std::numeric_limits<double>::max();

    for (const OrbitalStation& station : station_list) {
        if (!station_access_for_ship(ship.id, station.id)) continue;
        if (station_id && station.id != *station_id) continue;
        if (station.current_system_id != ship.current_system_id) {
            continue;
        }

        for (const DockingPort& port : station.ports) {
            const DockingReference reference{station.id, port.id};

            if (ship.docking_assist && *ship.docking_assist != reference) {
                continue;
            }

            const bool compatible = fits_port(ship, port);
            const bool occupied_by_other = port.occupied_ship
                && *port.occupied_ship != ship.id;
            const bool available = !occupied_by_other
                && !docking_port_reserved_by_other(reference, ship.id);

            if (!compatible || !available) {
                continue;
            }

            const Vec2 port_position = station.world_point(port.local_position);
            const Vec2 normal = station.world_direction(port.outward_normal);
            const double distance = (ship.stern_point() - port_position).length();

            if (distance >= best_distance) {
                continue;
            }

            best_distance = distance;
            best.has_port = true;
            best.station_id = station.id;
            best.port_id = port.id;
            best.distance = distance;
            const Vec2 stern_velocity = point_velocity(
                ship.body,
                ship.stern_point()
            );
            best.relative_speed = (
                stern_velocity - station_point_velocity(station, port_position)
            ).length();
            best.relative_angular_speed = std::abs(
                ship.body.angular_velocity - station.body.angular_velocity
            );
            // Для уже малого отклонения остаток сохраняет значение без
            // округления от прибавления и вычитания π на границе допуска.
            best.orientation_error = std::abs(std::remainder(
                ship.body.angle - angle_of(normal), 2.0 * constants::pi
            ));
            best.can_dock = distance <= 25.0
                && best.relative_speed <= 5.0
                && best.relative_angular_speed <= 2.0 * constants::pi / 180.0
                && best.orientation_error <= 12.0 * constants::pi / 180.0;
        }
    }

    return best;
}

bool Simulation::suitable_port_exists(std::uint32_t ship_id, std::uint32_t station_id) const {
    const auto* ship = find_spacecraft(ship_id);
    const auto* station = find_station(station_id);
    if (!ship || !station || ship->current_system_id != station->current_system_id) return false;
    return std::ranges::any_of(station->ports, [&](const auto& port) {
        return fits_port(*ship, port);
    });
}

bool Simulation::suitable_port_free(std::uint32_t ship_id, std::uint32_t station_id) const {
    const auto* ship = find_spacecraft(ship_id);
    return ship && docking_solution_for(*ship, station_id).has_port;
}

DockingResult Simulation::try_toggle_docking() {
    return try_toggle_docking_for_ship(active_spacecraft().id);
}

DockingResult Simulation::try_toggle_docking_for_ship(std::uint32_t ship_id,
    std::optional<std::uint32_t> station_id, bool bounded_approach) {
    auto* found = find_spacecraft_mutable(ship_id);
    if (!found) {
        return {false, false, "Spacecraft not found"};
    }
    Spacecraft& ship = *found;
    if (station_id && ship.docking && *station_id != ship.docking->station_id) {
        return {false, true, "Spacecraft is docked to another station"};
    }


    if (!ship.alive()) {
        return {false, false, "Destroyed spacecraft cannot dock"};
    }

    if (ship.warp_drive.active()) {
        return {false, false, "Docking is unavailable during warp"};
    }

    if (ship.docking) {
        OrbitalStation* station = find_station_mutable(ship.docking->station_id);
        DockingPort* port = station
            ? find_port_by_id(*station, ship.docking->port_id)
            : nullptr;

        if (!port) {
            return {false, true, "Invalid docking reference"};
        }

        unlatch_spacecraft(ship, *station, *port);
        return {true, false, {}};
    }

    if (ship.docking_assist) {
        ship.docking_assist.reset();
        return {true, false, "Soft capture disabled", false};
    }

    const DockingSolution solution = docking_solution_for(ship, station_id);

    if (!solution.has_port) {
        return {false, false, "No compatible free port"};
    }

    const DockingReference reference{solution.station_id, solution.port_id};

    if (solution.can_dock) {
        latch_spacecraft(ship, reference);
        return {true, true, {}};
    }

    if (bounded_approach && station_id && solution.distance <= 1200.0 &&
        solution.relative_speed <= 30.0 &&
        solution.relative_angular_speed <= 20.0 * constants::pi / 180.0) {
        ship.docking_assist = reference;
        return {true, false, "Bounded station approach enabled", true};
    }

    if (solution.distance <= 250.0
        && solution.relative_speed <= 25.0
        && solution.relative_angular_speed <= 20.0 * constants::pi / 180.0
        && solution.orientation_error <= 75.0 * constants::pi / 180.0) {
        ship.docking_assist = reference;
        return {true, false, "Soft capture enabled", true};
    }

    return {false, false, "Enter the docking corridor"};
}

// Соединяет корабль с выбранной станцией с сохранением импульса
void Simulation::latch_spacecraft(
    Spacecraft& ship,
    const DockingReference& reference
) {
    OrbitalStation* station = find_station_mutable(reference.station_id);
    DockingPort* port = station
        ? find_port_by_id(*station, reference.port_id)
        : nullptr;

    if (!port) {
        return;
    }

    const double station_mass = station->body.mass;
    const double ship_mass = ship.total_mass();
    const double total_mass = station_mass + ship_mass;
    // Центр масс и момент считаем по пристыкованной позиции корабля:
    // именно её задаст update_docked_ships после объединения
    const Vec2 docked_ship_position = station->world_point(port->local_position)
        + station->world_direction(port->outward_normal) * (ship.length * 0.5);
    const Vec2 new_center = (
        station->body.position * station_mass + docked_ship_position * ship_mass
    ) / total_mass;
    const Vec2 new_velocity = (
        station->body.velocity * station_mass + ship.body.velocity * ship_mass
    ) / total_mass;
    const double angular_momentum = station->body.inertia
        * station->body.angular_velocity
        + cross(
            station->body.position - new_center,
            station->body.velocity * station_mass
        )
        + ship.body.inertia * ship.body.angular_velocity
        + cross(
            docked_ship_position - new_center,
            ship.body.velocity * ship_mass
        );

    port->occupied_ship = ship.id;
    ship.current_system_id = station->current_system_id;
    ship.docking = reference;
    if (ship_telemetry.ship_id == ship.id) ship_telemetry = {};
    ship.docking_assist.reset();
    station->body.position = new_center;
    station->body.velocity = new_velocity;
    update_station_composite_properties(*station, true);
    station->body.angular_velocity = angular_momentum / station->body.inertia;
    update_docked_ships();
}

// Разделяет корабль и конкретную станцию равными импульсами
void Simulation::unlatch_spacecraft(
    Spacecraft& ship,
    OrbitalStation& station,
    DockingPort& port
) {
    const double total_mass = station.body.mass;
    const double ship_mass = ship.total_mass();
    const double remaining_mass = total_mass - ship_mass;
    const double common_angular_velocity = station.body.angular_velocity;
    const Vec2 composite_center = station.body.position;
    // Полный момент импульса композита относительно его центра масс
    const double total_angular_momentum = station.body.inertia
        * common_angular_velocity;
    const Vec2 structural_origin = station.structural_origin();
    const Vec2 ship_position = ship.body.position;
    const Vec2 ship_velocity = station_point_velocity(station, ship_position);
    // Защита от деления на ноль при вычитании массы корабля
    const Vec2 remaining_velocity = remaining_mass > 0.0
        ? (station.body.velocity * total_mass - ship_velocity * ship_mass)
            / remaining_mass
        : station.body.velocity;
    const Vec2 normal = station.world_direction(port.outward_normal);
    // Разделительный толчок физически приложен в точке порта
    const Vec2 port_position = station.world_point(port.local_position);

    port.occupied_ship.reset();
    ship.docking.reset();
    if (ship_telemetry.ship_id == ship.id) ship_telemetry = {};
    ship.docking_assist.reset();
    update_station_composite_properties(station, true);
    station.body.position = structural_origin + rotated(
        station.center_of_mass_offset,
        station.body.angle
    );
    station.body.velocity = remaining_velocity;
    station.body.angular_velocity = common_angular_velocity;
    ship.body.velocity = ship_velocity;
    ship.body.angular_velocity = common_angular_velocity;

    // Делим момент импульса с учётом переносных членов m·r×v:
    // остаток отдаём станции как телу с наибольшей инерцией
    const double residual_angular_momentum = total_angular_momentum
        - ship.body.inertia * ship.body.angular_velocity
        - cross(
            ship.body.position - composite_center,
            ship.body.velocity * ship_mass
        )
        - station.body.inertia * station.body.angular_velocity
        - cross(
            station.body.position - composite_center,
            station.body.velocity * station.body.mass
        );

    station.body.angular_velocity += residual_angular_momentum
        / station.body.inertia;

    const double separation_impulse = 1.0 / (
        1.0 / ship_mass + 1.0 / station.body.mass
    );
    const Vec2 impulse = normal * separation_impulse;

    // Импульс прикладываем к обоим телам в точке порта,
    // чтобы не создавать фантомный момент на станции
    ship.body.velocity += impulse / ship_mass;
    ship.body.angular_velocity += cross(
        port_position - ship.body.position,
        impulse
    ) / ship.body.inertia;
    station.body.velocity -= impulse / station.body.mass;
    station.body.angular_velocity -= cross(
        port_position - station.body.position,
        impulse
    ) / station.body.inertia;
    ship.body.position += normal * 2.0;
    update_docked_ships();
}

} // namespace sim
