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
static DockingPort* find_port_by_id(DockingHostWrite& station, std::size_t port_id) {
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
    const DockingHostRead& station,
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
    for (const auto& vessel : std::as_const(spacecraft_list)) {
        if (!vessel.docking_assist || vessel.docked()) {
            continue;
        }

        const DockingSolution solution = docking_solution_for(vessel, vessel.docking_assist->station_id);

        if (solution.has_port && solution.can_dock) {
            auto ship = write_flight(vessel.id);
            latch_spacecraft(*ship, {solution.station_id, solution.port_id});
        }
    }
}

// Ведет корабль к выбранному порту
double Simulation::apply_docking_assist(Maneuver& ship, double time_step) {
    const DockingReference reference = *ship.docking_assist;
    auto station = write_docking_host(reference.station_id);

    if (!station || ship.fuel_mass <= 0 || !station_access_for_ship(ship.id, reference.station_id)
        || station->current_system_id != ship.current_system_id) {
        ship.docking_assist.reset();
        return 0;
    }

    // Порт ищем по идентификатору, а не по индексу массива
    const DockingPort* port = find_port_by_id(*station, reference.port_id);

    if (!port
        || (port->occupied_ship && *port->occupied_ship != ship.id)
        || docking_port_reserved_by_other(reference, ship.id)) {
        ship.docking_assist.reset();
        return 0;
    }

    const Vec2 port_position = station->world_point(port->local_position);
    const Vec2 normal = station->world_direction(port->outward_normal);
    const auto stern = ship.world_point({-ship.hull.length * 0.5, 0});
    const Vec2 stern_offset = stern - port_position;
    const double angle_error = normalize_angle(angle_of(normal) - ship.body.angle);
    const double orientation_error = std::abs(angle_error);
    const double relative_angular_speed = std::abs(
        ship.body.angular_velocity - station->body.angular_velocity
    );
    const auto& colliders = world_entities().get<CollisionShape>(world_entities().resolve(ship.id)).colliders;
    const double maximum_collider_radius = std::accumulate(
        colliders.begin(),
        colliders.end(),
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
    double thrust = 0;
    double torque_limit = 0;
    double flow = 0;
    for (auto engine : ship.engines) {
        thrust += engine.maximum_thrust;
        torque_limit += engine.maximum_thrust * (engine.local_position - ship.assembly_mass.center).length();
        flow += engine.mass_flow_at_full_thrust();
    }
    if (thrust <= 0 || flow <= 0) {
        ship.docking_assist.reset();
        return 0;
    }
    const auto acceleration_limit = thrust / ship.body.mass;
    const auto angular_limit = torque_limit / ship.body.inertia;
    const auto staging_distance = std::min(60.0, port->corridor_length * 0.5);
    const auto final_angle = angle_of(normal);
    const auto center_from_stern = Vec2{ship.hull.length * 0.5, 0} + ship.assembly_mass.center;
    const auto target = port_position + normal * (aligned_for_corridor ? 0 : staging_distance)
        + rotated(center_from_stern, final_angle);
    const auto error = target - ship.body.position;
    const auto relative_velocity = ship.body.velocity - point_velocity(station->body, ship.body.position);
    // Уставки скорости позволяют затормозить в оставшемся расстоянии или угле.
    const auto desired_velocity = limited(error * 0.22, std::sqrt(acceleration_limit * error.length()));
    auto force = limited((desired_velocity - relative_velocity) * ship.body.mass * 1.6, thrust);
    const auto maximum_angular_speed = std::sqrt(angular_limit * orientation_error);
    const auto desired_angular_speed = clamp(angle_error * 0.6, -maximum_angular_speed, maximum_angular_speed);
    const auto relative_angular_velocity = ship.body.angular_velocity - station->body.angular_velocity;
    auto torque = clamp((desired_angular_speed - relative_angular_velocity) * ship.body.inertia * 1.6,
        -torque_limit, torque_limit);
    const auto inward_speed = std::max(0.0, -dot(relative_velocity, normal));
    const auto rotation_clearance = dot(rotated(center_from_stern, final_angle) -
        rotated(center_from_stern, ship.body.angle), normal);
    const auto braking_distance = inward_speed * inward_speed / (2 * acceleration_limit);
    if (!aligned_for_corridor && inward_speed > 0.05 &&
        dot(stern_offset, normal) < braking_distance + std::max(0.0, rotation_clearance) + 35.0) {
        force = normal * thrust;
        torque = 0;
    }
    const auto demand = force.length() / thrust + (torque_limit > 0 ? std::abs(torque) / torque_limit : 0);
    if (demand <= 0) return 0;
    const auto fraction = std::min({demand, 1.0, ship.fuel_mass / (flow * time_step)});
    const auto scale = fraction / demand;
    ship.body.apply_force(force * scale);
    ship.body.accumulated_torque += torque * scale;
    return flow * fraction * time_step;
}

// Пересчитывает массу и инерцию одной станции с пристыкованными кораблями
void Simulation::update_station_composite_properties(
    DockingHostWrite& station,
    bool preserve_center_of_mass
) {
    const Vec2 old_structural_origin = station.structural_origin();
    MassMoments moments;
    auto& world = world_entities();
    const auto host = world.resolve(station.id);
    for (const auto& port : station.ports) {
        if (!port.occupied_ship) continue;
        const auto* ship = find_spacecraft(*port.occupied_ship);
        if (!ship || ship->docking != DockingReference{station.id, port.id}) continue;
        const auto angle = angle_of(port.outward_normal);
        moments.add({ship->total_mass(), ship->assembly_mass.center, ship->moment_of_inertia()},
            port.local_position + rotated({ship->length * 0.5, 0}, angle), angle);
    }
    world.get<DockingPorts>(host).docked_mass = moments;
    moments.add(station.assembly_mass.unloaded);
    const auto combined = moments.properties();
    auto& state = world.get<AssemblyMass>(host);
    state.center = combined.center;
    state.center_radius = combined.center.length();
    station.body.mass = combined.mass;
    station.body.inertia = combined.inertia;

    if (!preserve_center_of_mass) {
        const auto old_position = station.body.position;
        station.body.position = old_structural_origin
            + rotated(combined.center, station.body.angle);
        const auto change = station.body.position - old_position;
        station.previous_position += rotated(change, station.previous_angle - station.body.angle);
        station.body.velocity += perpendicular(change) * station.body.angular_velocity;
    }
}

void Simulation::cancel_docking_assist(std::uint32_t ship_id) {
    auto& world = world_entities();
    if (auto* control = world.try_get<FlightControl>(world.resolve(ship_id))) control->docking_assist.reset();
}

bool Simulation::assign_cargo_amount(std::uint32_t id, std::uint64_t lots) {
    auto& world = world_entities();
    const auto entity = world.resolve(id);
    const auto* mass = world.try_get<AssemblyMass>(entity);
    if (!mass) return false;
    const auto old_mass = mass->unloaded.mass;
    if (!set_assembly_cargo(world, entity, lots)) return false;
    if (mass->unloaded.mass != old_mass) {
        const auto* ship = find_spacecraft(id);
        if (ship && ship->docking) {
            auto station = write_docking_host(ship->docking->station_id);
            if (station) {
                update_station_composite_properties(*station, false);
                update_docked_ships();
            }
        }
    }
    return true;
}

std::optional<bool> Simulation::apply_station_service(std::uint32_t ship_id,
    std::uint32_t station_id, bool refuel, std::uint64_t amount) {
    auto ship = write_flight(ship_id);
    auto station = write_docking_host(station_id);
    if (!ship || !ship->physically_present() || !station || !ship->docking || ship->docking->station_id != station_id ||
        !station_access_for_ship(ship_id, station_id)) return {};

    const double maximum = refuel ? ship->maximum_fuel_mass : ship->maximum_hit_points;
    const double old_quantity = refuel ? ship->fuel_mass : ship->hit_points;
    const double quantity = std::min(maximum, old_quantity + static_cast<double>(amount));
    if (!refuel) ship->hit_points = quantity;
    else if (quantity != old_quantity) {
        ship->set_fuel(quantity);
        update_station_composite_properties(*station, false);
        update_docked_ships();
    }
    return quantity == maximum;
}

// Синхронизирует пристыкованные корабли с их станциями
void Simulation::update_docked_ships() {
    auto& world = world_entities();
    for (auto [station, ports, carrier] : world.view<DockingPorts, Kinematics>()) {
        for (const auto& port : ports.ports) {
            if (!port.occupied_ship) continue;
            const auto ship = world.resolve(*port.occupied_ship);
            const auto* address = world.try_get<Location>(ship);
            const auto* dock = address ? std::get_if<Docked>(&address->value) : nullptr;
            if (!dock || dock->station != station || dock->port != port.id) continue;
            const auto& hull = world.get<Hull>(ship);
            const auto& mass = world.get<AssemblyMass>(ship);
            auto& motion = world.get<Kinematics>(ship);
            const auto port_position = carrier.position + rotated(port.local_position - world.get<AssemblyMass>(station).center,
                carrier.angle);
            const auto normal = rotated(port.outward_normal, carrier.angle).normalized();
            motion.angle = angle_of(normal);
            motion.position = port_position + rotated(Vec2{hull.length * 0.5, 0} + mass.center, motion.angle);
            world.get<PreviousTransform>(ship).position = motion.position;
            motion.velocity = carrier.velocity + perpendicular(motion.position - carrier.position) * carrier.angular_velocity;
            motion.angular_velocity = carrier.angular_velocity;
        }
    }
}

// Проверяет попадание коллайдера в коридор конкретной станции
bool Simulation::collider_in_docking_corridor(
    const DockingHostRead& station,
    const FlightRead& ship,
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

DockClass Simulation::required_dock_class(const FlightRead& ship) const {
    if (ship.length <= 80.0) {
        return DockClass::Small;
    }

    if (ship.length <= 250.0) {
        return DockClass::Medium;
    }

    return DockClass::Heavy;
}

bool Simulation::fits_port(const FlightRead& ship, const DockingPort& port) const {
    return ship.length <= port.maximum_ship_length &&
        dock_compatible(required_dock_class(ship), port.dock_class);
}

DockingSolution Simulation::docking_solution() const {
    return active_spacecraft_id ? docking_solution_for(active_spacecraft()) : DockingSolution{};
}

bool Simulation::docking_port_reserved_by_other(
    const DockingReference& reference,
    std::uint32_t ship_id
) const {
    return std::any_of(
        spacecraft_list.begin(),
        spacecraft_list.end(),
        [&](const SpacecraftRead& candidate) {
            return candidate.id != ship_id
                && candidate.docking_assist == reference;
        }
    );
}

// Ищет ближайший свободный совместимый порт во всей системе корабля
DockingSolution Simulation::docking_solution_for(const FlightRead& ship,
    std::optional<std::uint32_t> station_id) const {
    DockingSolution best;
    if (!ship.physically_present() || ship.warp_drive.active()) return best;
    double best_distance = std::numeric_limits<double>::max();

    if (const auto* own = find_docking_host(ship.id); own && std::ranges::any_of(own->ports,
        [](const auto& port) { return port.occupied_ship.has_value(); })) return best;
    const auto scan = [&](const auto& hosts) {
        for (const DockingHostRead& station : hosts) {
            if (station.id == ship.id) continue;
            if (const auto* carrier = find_spacecraft(station.id);
                carrier && (carrier->docked() || carrier->warp_drive.active() || !carrier->alive())) continue;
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
                    stern_velocity - point_velocity(station.body, port_position)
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

    };
    scan(station_list);
    scan(mobile_hosts);
    return best;
}

bool Simulation::suitable_port_exists(std::uint32_t ship_id, std::uint32_t station_id) const {
    const auto* ship = find_spacecraft(ship_id);
    const auto* station = find_docking_host(station_id);
    if (!ship || !station || !station->operational() || ship_id == station_id || ship->current_system_id != station->current_system_id) return false;
    return std::ranges::any_of(station->ports, [&](const auto& port) {
        return fits_port(*ship, port);
    });
}

bool Simulation::suitable_port_free(std::uint32_t ship_id, std::uint32_t station_id) const {
    const auto* ship = find_spacecraft(ship_id);
    return ship && docking_solution_for(*ship, station_id).has_port;
}

DockingResult Simulation::try_toggle_docking() {
    return try_toggle_docking_for_ship(active_spacecraft_id);
}

DockingResult Simulation::try_toggle_docking_for_ship(std::uint32_t ship_id,
    std::optional<std::uint32_t> station_id, bool bounded_approach) {
    auto found = write_flight(ship_id);
    if (!found) {
        return {false, false, "Spacecraft not found"};
    }
    FlightWrite& ship = *found;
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
        auto station = write_docking_host(ship.docking->station_id);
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

    const DockingSolution solution = docking_solution_for(ship.read, station_id);

    if (!solution.has_port) {
        return {false, false, "No compatible free port"};
    }

    const DockingReference reference{solution.station_id, solution.port_id};

    if (solution.can_dock) {
        latch_spacecraft(ship, reference);
        return {true, true, {}};
    }

    if (world_entities().get<Propulsion>(world_entities().resolve(ship.id)).engines.empty() || ship.fuel_mass <= 0) {
        return {false, false, "Soft capture requires propulsion and fuel"};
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
    FlightWrite& ship,
    const DockingReference& reference
) {
    auto station = write_docking_host(reference.station_id);
    DockingPort* port = station
        ? find_port_by_id(*station, reference.port_id)
        : nullptr;

    if (!port) {
        return;
    }

    const double station_mass = station->body.mass;
    const double ship_mass = ship.total_mass();
    const double total_mass = station_mass + ship_mass;
    const Vec2 new_center = station->body.position
        + (ship.body.position - station->body.position) * (ship_mass / total_mass);
    const auto relative_velocity = ship.body.velocity - station->body.velocity;
    const Vec2 new_velocity = station->body.velocity + relative_velocity * (ship_mass / total_mass);
    const double angular_momentum = station->body.inertia
        * station->body.angular_velocity
        + ship.body.inertia * ship.body.angular_velocity
        + cross(ship.body.position - new_center, relative_velocity * ship_mass);

    port->occupied_ship = ship.id;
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
    FlightWrite& ship,
    DockingHostWrite& station,
    DockingPort& port
) {
    const double ship_mass = ship.total_mass();
    const double common_angular_velocity = station.body.angular_velocity;
    const Vec2 composite_center = station.body.position;
    // Полный момент импульса композита относительно его центра масс
    const double total_angular_momentum = station.body.inertia
        * common_angular_velocity;
    const Vec2 structural_origin = station.structural_origin();
    const Vec2 ship_position = ship.body.position;
    const auto composite_velocity = station.body.velocity;
    const auto ship_relative_velocity = perpendicular(ship_position - composite_center) * common_angular_velocity;
    const Vec2 normal = station.world_direction(port.outward_normal);
    // Разделительный толчок физически приложен в точке порта
    const Vec2 port_position = station.world_point(port.local_position);

    port.occupied_ship.reset();
    ship.docking.reset();
    if (ship_telemetry.ship_id == ship.id) ship_telemetry = {};
    ship.docking_assist.reset();
    update_station_composite_properties(station, true);
    const auto remaining_relative_velocity = ship_relative_velocity * (-ship_mass / station.body.mass);
    station.body.position = structural_origin + rotated(
        station.center_of_mass_offset,
        station.body.angle
    );
    station.body.velocity = composite_velocity + remaining_relative_velocity;
    station.body.angular_velocity = common_angular_velocity;
    ship.body.velocity = composite_velocity + ship_relative_velocity;
    ship.body.angular_velocity = common_angular_velocity;

    // Делим момент импульса с учётом переносных членов m·r×v:
    // остаток отдаём станции как телу с наибольшей инерцией
    const double residual_angular_momentum = total_angular_momentum
        - ship.body.inertia * ship.body.angular_velocity
        - cross(
            ship.body.position - composite_center,
            ship_relative_velocity * ship_mass
        )
        - station.body.inertia * station.body.angular_velocity
        - cross(
            station.body.position - composite_center,
            remaining_relative_velocity * station.body.mass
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
    update_docked_ships();
}

} // namespace sim
