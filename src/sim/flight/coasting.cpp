#include <sim/simulation.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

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
    const auto& star = system->celestial_bodies.front();
    if (star.type != CelestialBodyType::Star || star.parent_body_id || star.mass <= 0 ||
        !std::isfinite(star.mass) || !std::isfinite(star.radius) || star.radius <= 0 ||
        !(radius > star.radius + 100)) {
        throw std::invalid_argument("civilian spawn requires a fixed central star");
    }
    const auto specification = [](const Engine& engine) {
        return std::tie(engine.name, engine.role, engine.local_position.x, engine.local_position.y,
            engine.maximum_thrust, engine.specific_impulse, engine.maximum_gimbal,
            engine.reverse_capable, engine.reverse_thrust_factor);
    };
    Spacecraft configuration;
    configuration.engines = std::move(loadout.engines);
    validate_passive_engines(configuration);
    auto model = std::ranges::find_if(civilian_models, [&](const auto& candidate) {
        return candidate.cargo_capacity == loadout.cargo_capacity_lots
            && std::ranges::equal(candidate.engines, configuration.engines, {}, specification, specification);
    });
    auto serial = next_entity_id;
    const auto identity = claim_entity_id(serial);
    const Vec2 radial{std::cos(phase), std::sin(phase)};
    const Vec2 velocity = perpendicular(radial) * std::sqrt(constants::gravitational_constant * star.mass / radius);
    ModelPlacement placement{{}, identity, system_id, radial * radius, velocity, 0, 0, {}};
    if (model == civilian_models.end()) {
        configuration.name = "Civilian coast";
        configuration.cargo_capacity_lots = loadout.cargo_capacity_lots;
        configuration.standard_ammo = configuration.homing_ammo = 0;
        configuration.colliders.push_back({{}, configuration.bounding_radius});
        auto candidate = prototype_catalog->snapshot();
        placement.model = define_spacecraft_model(*candidate, configuration);
        CivilianModel compiled{configuration.engines, loadout.cargo_capacity_lots, placement.model};
        civilian_models.reserve(civilian_models.size() + 1);
        publish_model(*candidate, placement);
        civilian_models.push_back(std::move(compiled));
        prototype_catalog = std::move(candidate);
    } else {
        placement.model = model->model;
        publish_model(*prototype_catalog, placement);
    }
    next_entity_id = serial;
    auto& world = world_entities();
    auto& equipment = world.get<Propulsion>(world.resolve(identity));
    for (std::size_t index = 0; index < configuration.engines.size(); ++index) {
        auto& thrust = world.get<EngineThrust>(equipment.engines[index]);
        thrust.gimbal_angle = configuration.engines[index].gimbal_angle;
        equipment.engine_work |= thrust.gimbal_angle != 0;
    }
    return identity;
}

void Simulation::pin_coast_detail(std::uint32_t ship, bool pin) {
    if (pin) coast_pins.insert(ship);
    else coast_pins.erase(ship);
}

void Simulation::update_isolated_coast_owners(double time_step) {
    coast_wakeups.clear();
    if (!isolated_coasting || time_step > constants::fixed_time_step) {
        if (!coast_owners.empty()) {
            coast_wakeups.assign(coast_owners.begin(), coast_owners.end());
            coast_owners.clear();
        }
        return;
    }
    // Группируем по системе без выделения узла на каждый объект. Второй участник
    // исключает всю группу до проверки кинематики и вычисления орбитальной скорости.
    struct Occupant {
        std::uint32_t system;
        const SpacecraftRead* ship{};
    };
    std::vector<Occupant> occupants;
    occupants.reserve(spacecraft_list.size() + station_list.size() + asteroid_list.size() +
        missile_list.size() + projectile_list.size());
    for (const auto& ship : std::as_const(spacecraft_list))
        if (ship.physically_present()) occupants.push_back({ship.current_system_id, &ship});
    for (const auto& station : std::as_const(station_list)) occupants.push_back({station.current_system_id});
    for (const auto& rock : asteroid_list) if (rock.alive) occupants.push_back({rock.current_system_id});
    for (const auto& item : missile_list) if (item.alive) occupants.push_back({item.current_system_id});
    for (const auto& item : projectile_list) if (item.alive) occupants.push_back({item.current_system_id});
    std::ranges::sort(occupants, {}, &Occupant::system);
    std::vector<std::uint32_t> eligible;
    eligible.reserve(spacecraft_list.size());
    for (std::size_t next = 0; next < occupants.size();) {
        const auto first = next++;
        const auto [system_id, candidate] = occupants[first];
        while (next < occupants.size() && occupants[next].system == system_id) ++next;
        if (!candidate || next - first != 1) continue;
        const auto& ship = *candidate;
        if (ship.id == active_spacecraft_id || coast_pins.contains(ship.id) || ship.docked() ||
            ship.warp_drive.active() || ship.docking_assist || !ship.engines.empty() ||
            !ship.turrets.empty() || civilian_acceleration.contains(ship.id)) continue;
        const auto* system = find_star_system(system_id);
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
        if (error <= 5e-12 * circular.length()) eligible.push_back(ship.id);
    }

    // Сохраняем неизменившихся владельцев, публикуем выходы в порядке ID.
    std::ranges::sort(eligible);
    auto old = coast_owners.begin();
    for (auto id : eligible) {
        while (old != coast_owners.end() && *old < id) {
            coast_wakeups.push_back(*old);
            old = coast_owners.erase(old);
        }
        if (old != coast_owners.end() && *old == id) ++old;
        else coast_owners.insert(old, id);
    }
    coast_wakeups.insert(coast_wakeups.end(), old, coast_owners.end());
    coast_owners.erase(old, coast_owners.end());
}

void Simulation::step_isolated_coast(std::uint32_t system, BodyView<false> body, PreviousTransform& previous,
    double time_step) {
    const auto& star = find_star_system(system)->celestial_bodies.front();
    const auto radius = body.position.length();
    const auto angular = std::sqrt(constants::gravitational_constant * star.mass / radius) / radius;
    const auto direction = dot(body.velocity, perpendicular(body.position)) >= 0 ? 1.0 : -1.0;
    const auto angle = direction * angular * time_step;
    previous = {body.position, body.angle};
    body.position = rotated(body.position, angle);
    body.velocity = rotated(body.velocity, angle);
    body.angle = normalize_angle(body.angle + body.angular_velocity * time_step);
    body.clear_accumulators();
    ++coast_work;
}

}
