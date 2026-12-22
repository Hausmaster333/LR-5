#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <utility>

namespace sim {

namespace {

bool finite_vector(Vec2 vector) {
    return std::isfinite(vector.x) && std::isfinite(vector.y);
}

bool positive(double value) {
    return std::isfinite(value) && value > 0.0;
}

void require_ship_field(const Spacecraft& ship, bool valid, std::string_view field) {
    if (!valid) throw std::invalid_argument("world: spacecraft " + std::to_string(ship.id)
        + " invalid " + std::string(field));
}

void validate_weapons(const Spacecraft& ship) {
    const auto validate_missile = [&](const MissileSpecification& missile, int ammo,
                                      std::string_view name) {
        const auto require = [&](bool ok, const char* field) {
            if (!ok) require_ship_field(ship, false, std::string(name) + "." + field);
        };
        const auto quantity = [&](double value) {
            return ammo > 0 ? positive(value) : travel::valid_quantity(value);
        };
        require(quantity(missile.wet_mass), "wet_mass");
        require(travel::valid_quantity(missile.fuel_mass) &&
            (missile.wet_mass == 0.0 ? missile.fuel_mass == 0.0 :
                missile.fuel_mass < missile.wet_mass), "fuel_mass");
        require(quantity(missile.maximum_thrust), "maximum_thrust");
        require(quantity(missile.specific_impulse), "specific_impulse");
        require(quantity(missile.collision_radius), "collision_radius");
        require(quantity(missile.lifetime), "lifetime");
        require(travel::valid_quantity(missile.seeker_range), "seeker_range");
        require(travel::valid_quantity(missile.turn_rate), "turn_rate");
        if (ammo == 0) return;
        const double dry_mass = missile.dry_mass();
        const double full_mass = dry_mass + missile.fuel_mass;
        require(positive(full_mass), "mass");
        require(positive(0.5 * full_mass * missile.collision_radius * missile.collision_radius),
            "inertia");
        const double exhaust_speed = missile.specific_impulse * constants::standard_gravity;
        require(positive(exhaust_speed) && positive(missile.maximum_thrust / exhaust_speed),
            "mass_flow");
        require(positive(missile.maximum_thrust / dry_mass), "maximum_acceleration");
    };
    validate_missile(ship.standard_missile, ship.standard_ammo, "standard_missile");
    validate_missile(ship.homing_missile, ship.homing_ammo, "homing_missile");

    const auto& railgun = ship.railgun;
    const bool armed = ship.railgun_ammo > 0 && !ship.turrets.empty();
    const auto quantity = [&](double value) {
        return armed ? positive(value) : travel::valid_quantity(value);
    };
    require_ship_field(ship, quantity(railgun.projectile_mass), "railgun.projectile_mass");
    require_ship_field(ship, quantity(railgun.projectile_radius), "railgun.projectile_radius");
    require_ship_field(ship, quantity(railgun.muzzle_velocity) &&
        std::isfinite(railgun.muzzle_velocity * railgun.muzzle_velocity), "railgun.muzzle_velocity");
    require_ship_field(ship, quantity(railgun.projectile_lifetime), "railgun.projectile_lifetime");
    require_ship_field(ship, travel::valid_quantity(railgun.reload_time), "railgun.reload_time");
    if (armed) {
        require_ship_field(ship, positive(0.5 * railgun.projectile_mass *
            railgun.projectile_radius * railgun.projectile_radius), "railgun.projectile_inertia");
        require_ship_field(ship, positive(railgun.projectile_mass * railgun.muzzle_velocity),
            "railgun.recoil");
    }

    for (std::size_t index = 0; index < ship.turrets.size(); ++index) {
        const auto& turret = ship.turrets[index];
        const auto require = [&](bool ok, const char* field) {
            if (!ok) require_ship_field(ship, false,
                "turrets[" + std::to_string(index) + "]." + field);
        };
        require(finite_vector(turret.local_position), "local_position");
        require(std::isfinite(turret.local_angle), "local_angle");
        require(std::isfinite(turret.desired_local_angle), "desired_local_angle");
        require(std::isfinite(turret.desired_local_angle - turret.local_angle), "angle_difference");
        require(travel::valid_quantity(turret.maximum_turn_rate), "maximum_turn_rate");
        require(travel::valid_quantity(turret.aim_error) && turret.aim_error <= constants::pi,
            "aim_error");
        require(!turret.has_firing_solution, "has_firing_solution");
        require(turret.reload_timer == 0.0, "reload_timer");
        require(turret.muzzle_flash_timer == 0.0, "muzzle_flash_timer");
    }
}

void validate_ship_configuration(const Spacecraft& ship) {
    const auto require = [&](bool ok, const char* field) { require_ship_field(ship, ok, field); };
    require(positive(ship.length), "length");
    require(positive(ship.width), "width");
    require(positive(ship.dry_mass), "dry_mass");
    require(positive(ship.bounding_radius), "bounding_radius");
    require(positive(ship.maximum_hit_points), "maximum_hit_points");
    require(positive(ship.impact_energy_per_hit_point), "impact_energy_per_hit_point");
    require(travel::valid_quantity(ship.hit_points) && ship.hit_points <= ship.maximum_hit_points,
        "hit_points");
    require(travel::valid_quantity(ship.maximum_fuel_mass), "maximum_fuel_mass");
    require(travel::valid_quantity(ship.fuel_mass) && ship.fuel_mass <= ship.maximum_fuel_mass,
        "fuel_mass");
    require(travel::valid_quantity(ship.warp_energy_j), "warp_energy_j");
    require(travel::valid_quantity(ship.radar_range), "radar_range");
    require(travel::valid_quantity(ship.target_acquisition_range), "target_acquisition_range");
    for (std::size_t index = 0; index < ship.colliders.size(); ++index) {
        const auto& collider = ship.colliders[index];
        if (!finite_vector(collider.local_center)) require_ship_field(ship, false,
            "colliders[" + std::to_string(index) + "].local_center");
        if (!positive(collider.radius)) require_ship_field(ship, false,
            "colliders[" + std::to_string(index) + "].radius");
    }
}

// Стартовый профиль не содержит событий и резервов незавершённого рейса.
void validate_starting_flight(const Spacecraft& ship) {
    const auto& warp = ship.warp_drive;
    const auto reject = [&](const char* field) {
        throw std::invalid_argument("world: spacecraft " + std::to_string(ship.id) + " invalid starting " + field);
    };
    if (warp.state != WarpState::Idle) {
        reject("warp state");
    }
    const auto& route = warp.route;
    if (warp.issue != WarpIssue::None || warp.state_timer != 0.0 || warp.phase_ticks != 0 ||
        warp.transit_ticks != 0 || warp.admitted_tick != 0 || warp.transit_id != 0 ||
        warp.current_route_index != 0 || warp.reserved_gate != 0 || warp.request_order != 0 ||
        route.success || !route.error.empty() || !route.node_ids.empty() || !route.beacon_ids.empty() ||
        !route.legs.empty() || !route.implicit_legs.empty() || route.hybrid_profile ||
        route.total_estimated_time != 0.0 || route.total_risk != 0.0 || route.total_cost != 0.0 ||
        route.graph_revision != 0) {
        reject("warp progress");
    }
    for (double duration : {warp.preparation_duration, warp.opening_duration, warp.transit_duration,
                            warp.exit_duration, warp.cooldown_duration}) {
        if (duration != 0.0 && !travel::duration_ticks(duration)) {
            reject("warp duration");
        }
    }
    if (ship.next_missile_hatch < 0 || ship.next_missile_hatch > 1 ||
        (ship.turrets.empty() ? ship.next_turret != 0 : ship.next_turret >= ship.turrets.size()) ||
        ship.standard_ammo < 0 || ship.homing_ammo < 0 || ship.railgun_ammo < 0 ||
        ship.weapon_cooldown != 0.0) reject("game inventory state");
    if (ship.docking_assist || ship.selected_target || ship.body.accumulated_force.x != 0.0 ||
        ship.body.accumulated_force.y != 0.0 || ship.body.accumulated_torque != 0.0 ||
        std::ranges::any_of(ship.engines, [](const Engine& engine) {
            return engine.active || engine.reversing || engine.actual_thrust != 0.0;
        })) {
        reject("transient flight state");
    }
}

}

void Simulation::validate_passive_engines(const Spacecraft& ship) {
    for (std::size_t index = 0; index < ship.engines.size(); ++index) {
        const auto& engine = ship.engines[index];
        const auto require = [&](bool ok, const char* field) {
            if (!ok) throw std::invalid_argument("world: spacecraft " + std::to_string(ship.id)
                + " engine " + std::to_string(index) + " invalid " + field);
        };
        require(finite_vector(engine.local_position), "local_position");
        require(travel::valid_quantity(engine.maximum_thrust), "maximum_thrust");
        require(travel::valid_quantity(engine.specific_impulse) &&
            (engine.maximum_thrust == 0.0 || engine.specific_impulse > 0.0) &&
            std::isfinite(engine.mass_flow_at_full_thrust()), "specific_impulse");
        require(travel::valid_quantity(engine.maximum_gimbal) && std::isfinite(engine.gimbal_angle) &&
            std::abs(engine.gimbal_angle) <= engine.maximum_gimbal, "gimbal");
        require(travel::valid_quantity(engine.reverse_thrust_factor) &&
            engine.reverse_thrust_factor <= 1.0, "reverse_thrust_factor");
        require(!engine.active && !engine.reversing && engine.actual_thrust == 0.0, "passive state");
    }
}

void Simulation::validate_spacecraft_pose(const Spacecraft& ship) {
    const auto require = [&](bool ok, const char* field) {
        if (!ok) throw std::invalid_argument("world: spacecraft " + std::to_string(ship.id)
            + " invalid " + field);
    };
    require(finite_vector(ship.body.position), "body.position");
    require(finite_vector(ship.body.velocity), "body.velocity");
    require(std::isfinite(ship.body.angle) && std::isfinite(ship.body.angular_velocity), "body.rotation");
    require(positive(ship.body.mass), "body.mass");
    require(positive(ship.body.inertia), "body.inertia");
}

Simulation::Simulation(WorldDefinition definition, std::uint32_t seed) {
    load_definition(std::move(definition), seed);
    session_generation_value = 1;
}

void Simulation::reset(WorldDefinition definition, std::uint32_t seed) {
    Simulation candidate(EmptySession{});
    candidate.isolated_coasting = isolated_coasting;
    candidate.replenish_station_fields = replenish_station_fields;
    candidate.load_definition(std::move(definition), seed);
    publish_session(candidate);
}

void Simulation::publish_session(Simulation& candidate) {
    if (session_generation_value == std::numeric_limits<std::uint64_t>::max())
        throw std::overflow_error("simulation session identity exhausted");
    static_assert(std::is_nothrow_move_assignable_v<WorldState>);
    candidate.session_generation_value = session_generation_value + 1;
    static_cast<WorldState&>(*this) = std::move(static_cast<WorldState&>(candidate));
}

void Simulation::load_definition(WorldDefinition definition, std::uint32_t seed) {
    seed_value = seed;
    random_generator.seed(seed);
    universe_state = std::move(definition.universe);
    world_lookup = build_world_lookup(universe_state);
    spacecraft_list = std::move(definition.spacecraft);
    station_list = std::move(definition.stations);
    asteroid_list = std::move(definition.asteroids);
    std::uint32_t largest = 0;
    const auto account = [&](auto id) { largest = std::max(largest, id); };
    for (const auto& galaxy : universe_state.galaxies) {
        account(galaxy.id);
        for (const auto& system : galaxy.star_systems) {
            account(system.id);
            for (const auto& body : system.celestial_bodies) account(body.id);
            for (const auto& beacon : system.navigation_beacons) account(beacon.id);
        }
    }
    for (const auto& node : route_graph().nodes()) account(node.id);
    for (const auto& edge : route_graph().edges()) account(edge.gate_id);
    for (const auto& station : station_list) account(station.id);
    for (const auto& rock : asteroid_list) account(rock.id);
    for (std::size_t n = 0; n < spacecraft_list.size(); ++n) {
        auto& ship = spacecraft_list[n];
        validate_starting_flight(ship);
        validate_passive_engines(ship);
        validate_ship_configuration(ship);
        validate_weapons(ship);
        const double starting_fuel = ship.fuel_mass;
        ship.fuel_mass = ship.maximum_fuel_mass;
        require_ship_field(ship, positive(ship.total_mass()), "body.mass at maximum_fuel_mass");
        require_ship_field(ship, positive(ship.moment_of_inertia()), "body.inertia at maximum_fuel_mass");
        ship.fuel_mass = starting_fuel;
        ship.update_mass_properties();
        validate_spacecraft_pose(ship);
        account(ship.id);
        if (!spacecraft_indices.emplace(ship.id, n).second)
            throw std::invalid_argument("world: duplicate spacecraft ID");
    }
    if (largest == std::numeric_limits<std::uint32_t>::max())
        throw std::invalid_argument("world: exhausted entity IDs");
    next_entity_id = largest + 1;
    active_spacecraft_id = definition.active_ship;
    const auto* pilot = find_spacecraft(active_spacecraft_id);
    if (!pilot || !pilot->alive()) throw std::invalid_argument("world: active spacecraft does not exist or is destroyed");
    active_star_system_id = pilot->current_system_id;
    validate_world();
    if (!definition.initial_docking.empty()) {
        // У профиля один источник занятости порта, не две конкурирующие записи.
        const bool legacy_docking = std::ranges::any_of(spacecraft_list, &Spacecraft::docked) ||
            std::ranges::any_of(station_list, [](const OrbitalStation& station) {
                return std::ranges::any_of(station.ports, [](const DockingPort& port) {
                    return port.occupied_ship.has_value();
                });
            });
        if (legacy_docking) {
            throw std::invalid_argument("world: canonical and legacy docking placements cannot be mixed");
        }
        for (const auto& placement : definition.initial_docking) {
            const auto context = [&] {
                return "world: spacecraft " + std::to_string(placement.ship) + " station "
                    + std::to_string(placement.station) + " port " + std::to_string(placement.port);
            };
            auto* ship = find_spacecraft_mutable(placement.ship);
            auto* station = find_station_mutable(placement.station);
            if (!ship || !station || ship->docked() || ship->current_system_id != station->current_system_id) {
                throw std::invalid_argument(context() + ": invalid starting docking placement");
            }
            const auto port = std::ranges::find(station->ports, placement.port, &DockingPort::id);
            if (port == station->ports.end()) throw std::invalid_argument(context() + ": unknown port");
            if (port->occupied_ship) throw std::invalid_argument(context() + ": occupied by spacecraft "
                + std::to_string(*port->occupied_ship));
            if (!fits_port(*ship, *port)) throw std::invalid_argument(context() + ": incompatible port");
            ship->docking = DockingReference{station->id, port->id};
            port->occupied_ship = ship->id;
        }
    }
    for (const auto& station : station_list) {
        const auto finite_positive = [](double value) { return std::isfinite(value) && value > 0.0; };
        if (!finite_positive(station.dry_mass) || !finite_positive(station.base_mass()) ||
            !std::isfinite(station.stationkeeping_fuel_mass) || station.stationkeeping_fuel_mass < 0.0 ||
            !finite_positive(station.width) || !finite_positive(station.height) ||
            !std::isfinite(station.shield_radius) || station.shield_radius < 0.0 ||
            !finite_vector(station.body.position) || !finite_vector(station.body.velocity) ||
            !finite_vector(station.center_of_mass_offset) || !std::isfinite(station.body.angle) ||
            !std::isfinite(station.body.angular_velocity) ||
            std::ranges::any_of(station.colliders, [&](const StationCollider& collider) {
                return !finite_vector(collider.local_center) || !finite_positive(collider.radius);
            })) {
            throw std::invalid_argument("world: station " + std::to_string(station.id) + " invalid geometry");
        }
        std::set<std::size_t> ports;
        for (const auto& port : station.ports) {
            if (!ports.insert(port.id).second) throw std::invalid_argument("world: station "
                + std::to_string(station.id) + " duplicate port ID " + std::to_string(port.id));
            if (!finite_vector(port.local_position) || !finite_vector(port.outward_normal) ||
                !finite_positive(port.outward_normal.length_squared()) ||
                !finite_positive(port.maximum_ship_length) || !finite_positive(port.corridor_half_width) ||
                !finite_positive(port.corridor_length)) {
                throw std::invalid_argument("world: station " + std::to_string(station.id) + " invalid port geometry");
            }
            if (!port.occupied_ship) continue;
            const auto* ship = find_spacecraft(*port.occupied_ship);
            if (!ship || ship->current_system_id != station.current_system_id ||
                ship->docking != DockingReference{station.id, port.id} || !fits_port(*ship, port))
                throw std::invalid_argument("world: station " + std::to_string(station.id) + " port "
                    + std::to_string(port.id) + " inconsistent spacecraft " + std::to_string(*port.occupied_ship));
        }
    }
    for (const auto& ship : spacecraft_list) {
        if (!ship.docking) continue;
        const auto* station = find_station(ship.docking->station_id);
        if (!station || station->current_system_id != ship.current_system_id ||
            !std::ranges::any_of(station->ports, [&](const DockingPort& port) {
                return port.id == ship.docking->port_id && port.occupied_ship == ship.id;
            }))
            throw std::invalid_argument("world: spacecraft docking reference is not paired with a port");
    }
    circular_pair = std::move(definition.circular_pair);
    validate_circular_pair();
    update_universe();
    for (const auto& galaxy : universe_state.galaxies) {
        for (const auto& system : galaxy.star_systems) {
            for (const auto& body : system.celestial_bodies) {
                if (!finite_vector(body.body.position) || !finite_vector(body.body.velocity)) {
                    throw std::invalid_argument("world: celestial body " + std::to_string(body.id) + " nonfinite orbital pose");
                }
            }
            for (const auto& beacon : system.navigation_beacons) {
                if (!finite_vector(beacon.body.position) || !finite_vector(beacon.body.velocity)) {
                    throw std::invalid_argument("world: beacon " + std::to_string(beacon.id) + " nonfinite orbital pose");
                }
            }
        }
    }
    for (auto& asteroid : asteroid_list) {
        if (asteroid.motion == AsteroidMotion::Static && !sample_static_asteroid(asteroid, 0.0)) {
            throw std::invalid_argument("world: asteroid " + std::to_string(asteroid.id) + " invalid static orbit");
        }
        if (!finite_vector(asteroid.body.position) || !finite_vector(asteroid.body.velocity) ||
            !std::isfinite(asteroid.body.angle) || !std::isfinite(asteroid.body.angular_velocity) ||
            !std::isfinite(asteroid.radius) || asteroid.radius <= 0.0 ||
            !std::isfinite(asteroid.body.mass) || asteroid.body.mass <= 0.0 ||
            !std::isfinite(asteroid.body.inertia) || asteroid.body.inertia <= 0.0) {
            throw std::invalid_argument("world: asteroid " + std::to_string(asteroid.id) + " invalid physical state");
        }
        asteroid.previous_position = asteroid.body.position;
    }
    std::set<std::uint32_t> orbital_placements;
    for (auto id : definition.initial_orbit_stations) {
        auto* station = find_station_mutable(id);
        if (!station) throw std::invalid_argument("world: initial station orbit refers to an unknown station");
        const auto* system = find_star_system(station->current_system_id);
        const auto* parent = find_celestial_body(*system, station->orbit_parent_body_id);
        if (!orbital_placements.insert(id).second) {
            throw std::invalid_argument("world: repeated orbital station placement");
        }
        if (!valid_stationkeeping_target(*station)) {
            throw std::invalid_argument("world: station " + std::to_string(id) + " invalid start orbit or periapsis");
        }
        // Орбита описывает конструктивный центр. Смещение сборки вычисляется ниже.
        station->center_of_mass_offset = {};
        station->body.position = physical_celestial_position_at(system->id, parent->id, 0.0)
            + OrbitalMotionSystem::orbit_position(station->target_orbit, parent->mass, 0.0);
        station->body.velocity = physical_celestial_velocity_at(system->id, parent->id, 0.0)
            + OrbitalMotionSystem::orbit_velocity(station->target_orbit, parent->mass, 0.0);
        station->body.mass = station->base_mass();
        station->body.inertia = station->body.mass *
            (station->width * station->width + station->height * station->height) / 12.0;
        if (!std::isfinite(station->body.position.x) || !std::isfinite(station->body.position.y) ||
            !std::isfinite(station->body.velocity.x) || !std::isfinite(station->body.velocity.y) ||
            !std::isfinite(station->body.inertia)) {
            throw std::invalid_argument("world: station " + std::to_string(id) + " nonfinite orbital placement");
        }
        station->previous_position = station->body.position;
    }
    std::set<std::uint32_t> placed_ships;
    for (const auto& placement : definition.beacon_placements) {
        auto* ship = find_spacecraft_mutable(placement.ship);
        const auto* beacon = find_beacon(placement.beacon);
        const auto* system = find_star_system_for_beacon(placement.beacon);
        if (!ship || !beacon || !system || ship->current_system_id != system->id || ship->docked() ||
            !placed_ships.insert(placement.ship).second) {
            throw std::invalid_argument("world: invalid initial beacon placement");
        }
        ship->body.position = ship->previous_position = beacon->body.position;
        ship->body.velocity = beacon->body.velocity;
    }
    warp_work.reserve(spacecraft_list.size());
    for (auto& station : station_list) {
        if (station.stationkeeping_enabled && !valid_stationkeeping_target(station)) {
            throw std::invalid_argument("world: station " + std::to_string(station.id) + " invalid stationkeeping target");
        }
        const auto old_offset = rotated(station.center_of_mass_offset, station.body.angle);
        update_station_composite_properties(station, false);
        const auto new_offset = rotated(station.center_of_mass_offset, station.body.angle);
        station.body.velocity += perpendicular(new_offset - old_offset) * station.body.angular_velocity;
        station.previous_position = station.body.position;
        if (!finite_vector(station.body.position) || !finite_vector(station.body.velocity) ||
            !std::isfinite(station.body.mass) || !std::isfinite(station.body.inertia)) {
            throw std::invalid_argument("world: station " + std::to_string(station.id) + " nonfinite composite pose");
        }
    }
    update_docked_ships();
    for (auto& ship : spacecraft_list) {
        validate_spacecraft_pose(ship);
        ship.previous_position = ship.body.position;
    }
    for (auto id : definition.initial_field_stations) {
        const auto* station = find_station_mutable(id);
        if (!station) throw std::invalid_argument("world: initial field refers to an unknown station");
        if (!asteroid_field_anchors.try_emplace(station->current_system_id, id).second)
            throw std::invalid_argument("world: multiple initial field anchors in one system");
        const auto& system = *find_star_system(station->current_system_id);
        validate_field_profile(*station, system);
        replenish_asteroids(*station, system, random_generator, true);
    }
    if (!definition.keep_starting_asteroids) asteroid_list.clear();
}

void Simulation::validate_circular_pair() {
    if (!circular_pair) return;
    const auto& pair = *circular_pair;
    const auto* system = find_star_system(pair.system);
    const auto* primary = system ? find_celestial_body(*system, pair.primary) : nullptr;
    const auto* secondary = system ? find_celestial_body(*system, pair.secondary) : nullptr;
    if (!primary || !secondary || primary == secondary || secondary->parent_body_id != primary->id ||
        !std::isfinite(primary->mass) || primary->mass <= 0 ||
        !std::isfinite(secondary->mass) || secondary->mass <= 0 ||
        !std::isfinite(pair.separation) || pair.separation <= primary->radius + secondary->radius ||
        !std::isfinite(pair.phase) || !std::isfinite(pair.epoch))
        throw std::invalid_argument("world: invalid circular pair");
    pair_angular_velocity = std::sqrt(constants::gravitational_constant *
        (primary->mass + secondary->mass) / std::pow(pair.separation, 3.0));
    if (!std::isfinite(pair_angular_velocity) || pair_angular_velocity <= 0)
        throw std::invalid_argument("world: invalid circular pair frequency");
    if (pair.clockwise) pair_angular_velocity = -pair_angular_velocity;
}

} // namespace sim
