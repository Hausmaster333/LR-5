#include <sim/simulation.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace sim {

std::uint32_t Simulation::add_civilian_coaster(std::uint32_t system_id, double radius, double phase) {
    return add_civilian_coaster(system_id, radius, phase, {});
}

std::uint32_t Simulation::add_civilian_coaster(std::uint32_t system_id, double radius, double phase,
    CivilianLoadout loadout) {
    const auto* system = find_star_system(system_id);
    if (!system || system->celestial_bodies.size() != 1 || !std::isfinite(radius)
        || !std::isfinite(phase) || radius <= system->celestial_bodies.front().radius + 100
        || radius > 1e13) {
        throw std::invalid_argument("invalid circular civilian spawn");
    }
    auto reserved = next_entity_id;
    const auto identity = claim_entity_id(reserved);
    const auto& star = system->celestial_bodies.front();
    if (star.type != CelestialBodyType::Star || star.parent_body_id || star.mass <= 0 ||
        !std::isfinite(star.mass) || !std::isfinite(star.radius) || star.radius <= 0 ||
        !(radius > star.radius + 100)) {
        throw std::invalid_argument("civilian spawn requires a fixed central star");
    }
    Spacecraft ship;
    ship.id = identity;
    ship.current_system_id = system_id;
    ship.name = "Civilian coast";
    ship.engines = std::move(loadout.engines);
    validate_passive_engines(ship);
    ship.cargo_capacity_lots = loadout.cargo_capacity_lots;
    ship.standard_ammo = ship.homing_ammo = 0;
    ship.colliders.push_back({{}, ship.bounding_radius});
    const Vec2 radial{std::cos(phase), std::sin(phase)};
    ship.body.position = ship.previous_position = radial * radius;
    ship.body.velocity = perpendicular(radial) * std::sqrt(constants::gravitational_constant * star.mass / radius);
    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();
    validate_spacecraft_pose(ship);
    if (!spacecraft_indices.emplace(ship.id, spacecraft_list.size()).second) {
        throw std::logic_error("duplicate civilian ship identity");
    }
    try {
        spacecraft_list.push_back(std::move(ship));
    } catch (...) {
        spacecraft_indices.erase(identity);
        throw;
    }
    next_entity_id = reserved;
    return identity;
}

void Simulation::pin_coast_detail(std::uint32_t ship, bool pin) {
    if (pin) coast_pins.insert(ship);
    else coast_pins.erase(ship);
}

void Simulation::update_isolated_coast_owners(double time_step) {
    std::set<std::uint32_t> previous;
    previous.swap(coast_owners);
    coast_wakeups.clear();
    if (!isolated_coasting || time_step > constants::fixed_time_step) {
        coast_wakeups.reserve(previous.size());
        for (auto id : previous) coast_wakeups.push_back(id);
        return;
    }
    std::map<std::uint32_t, std::size_t> occupants;
    for (const auto& ship : spacecraft_list) {
        if (ship.alive() && ship.warp_drive.state != WarpState::Transit) ++occupants[ship.current_system_id];
    }
    for (const auto& station : station_list) ++occupants[station.current_system_id];
    for (const auto& rock : asteroid_list) if (rock.alive) ++occupants[rock.current_system_id];
    for (const auto& item : missile_list) if (item.alive) ++occupants[item.current_system_id];
    for (const auto& item : projectile_list) if (item.alive) ++occupants[item.current_system_id];
    for (const auto& ship : spacecraft_list) {
        if (!ship.alive() || ship.id == active_spacecraft_id || coast_pins.contains(ship.id) || ship.docked() ||
            ship.warp_drive.active() || ship.docking_assist || !ship.engines.empty() ||
            !ship.turrets.empty() || civilian_acceleration.contains(ship.id) ||
            occupants[ship.current_system_id] != 1) continue;
        const auto* system = find_star_system(ship.current_system_id);
        if (!system || system->celestial_bodies.size() != 1) continue;
        const auto& star = system->celestial_bodies.front();
        if (star.type != CelestialBodyType::Star || star.parent_body_id || star.mass <= 0 || disabled_gravity_sources.contains(star.id)) continue;
        const auto r = ship.body.position.length();
        if (!std::isfinite(r) || r <= star.radius + ship.bounding_radius + 100 ||
            !std::isfinite(ship.body.velocity.length_squared())) continue;
        const auto circular = perpendicular(ship.body.position) *
            (std::sqrt(constants::gravitational_constant * star.mass / r) / r);
        // Проверяем фактическую скорость и сохраняем её без привязки к идеальной окружности.
        const auto error = std::min((ship.body.velocity - circular).length(),
                                    (ship.body.velocity + circular).length());
        if (error <= 5e-12 * circular.length()) coast_owners.insert(ship.id);
    }
    for (auto id : previous) if (!coast_owners.contains(id)) coast_wakeups.push_back(id);
}

bool Simulation::step_isolated_coast(Spacecraft& ship, double time_step) {
    if (!coast_owners.contains(ship.id)) return false;
    const auto& star = find_star_system(ship.current_system_id)->celestial_bodies.front();
    const auto radius = ship.body.position.length();
    const auto angular = std::sqrt(constants::gravitational_constant * star.mass / radius) / radius;
    const auto direction = dot(ship.body.velocity, perpendicular(ship.body.position)) >= 0 ? 1.0 : -1.0;
    const auto angle = direction * angular * time_step;
    ship.previous_position = ship.body.position;
    ship.body.position = rotated(ship.body.position, angle);
    ship.body.velocity = rotated(ship.body.velocity, angle);
    ship.body.angle = normalize_angle(ship.body.angle + ship.body.angular_velocity * time_step);
    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();
    ship.body.clear_accumulators();
    update_spacecraft_timers(ship, time_step);
    ++coast_work;
    return true;
}

}
