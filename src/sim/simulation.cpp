#include "sim/flight/targeting.hpp"
#include "sim/simulation.hpp"
#include "physics/gravity_frame.hpp"
#include "sim/agents/agent_simulation.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace sim {

void Simulation::notify_damage(ecs::Entity entity) {
    if (!agent_controller) return;
    if (const auto* identity = world_entities().try_get<Identity>(entity)) agent_controller->awaken(identity->id);
}

Simulation::Simulation(const Simulation& other)
    : WorldState(other) {
    if (agent_controller) AgentSimulation::clear_snapshot(*this);
}

bool Simulation::queue_civilian_acceleration(std::uint32_t ship_id, Vec2 acceleration, double reserve) {
    const auto* ship = find_spacecraft(ship_id);
    if (!ship || !ship->alive() || ship->docked() || ship->warp_drive.active() || ship->engines.empty() ||
        !std::isfinite(acceleration.x) || !std::isfinite(acceleration.y) ||
        !std::isfinite(reserve) || reserve < 0 || ship->fuel_mass <= reserve) return false;
    civilian_acceleration.insert_or_assign(ship_id, std::pair{acceleration, reserve});
    return true;
}

// Только цикл сессии продвигает часы; варп обрабатывает готовую границу.
void Simulation::update_warp_drives(SimTick target_tick) {
    warp_work.reserve(spacecraft_list.size());
    std::vector<PendingWarp> pending;
    while (clock.tick() < target_tick) {
        collect_warp_phase_work(pending);
        if (pending.empty()) {
            auto deadline = scheduler.next_due();
            if (next_storm && (!deadline || *next_storm < *deadline)) deadline = next_storm;
            if (!deadline || *deadline > target_tick) {
                clock.advance_to(target_tick);
                if (!storm_ids.empty()) update_storms();
                break;
            }
            clock.advance_to(std::max(clock.tick() + 1, *deadline));
        } else {
            clock.advance_to(clock.tick() + 1);
        }
        if (!storm_ids.empty() || next_storm) update_storms();
        // Сначала выходы, затем ранее активные фазы в порядке заявок.
        process_warp_boundary(pending);
    }
}

void Simulation::require_independent_clock() const {
    if (agent_controller && agent_controller->session_owned)
        throw std::logic_error("session owns this simulation clock");
}

void Simulation::step(double time_step, const ControlState& controls) {
    require_independent_clock();
    advance_physics(time_step, controls);
}

void Simulation::advance_physics(double time_step, const ControlState& controls) {
    if (!std::isfinite(time_step) || time_step <= 0.0) {
        return;
    }

    const auto target_tick = clock.prepare_step(time_step);
    last_time_step = time_step;

    // Небесные тела уже опубликованы на левой границе предыдущим шагом.
    // Сначала перемещаем все физические объекты.
    update_warp_drives(target_tick);
    GravityFrame gravity{*this, time_step};
    update_spacecrafts(time_step, controls, gravity);
    civilian_acceleration.clear();
    update_stations(time_step, gravity);
    resolve_docking_assists();
    update_missiles(time_step);
    update_projectiles(time_step);
    update_asteroids(time_step);

    // Переводим небесные тела в новый момент времени
    clock.publish();
    update_universe();

    // Затем обрабатываем контакты и удаляем разрушенные объекты
    resolve_collisions();
    remove_dead_entities();
    update_docked_ships();
    if (replenish_station_fields) maintain_station_asteroid_fields();
}

void Simulation::publish_model(const PrototypeCatalog& catalog, const ModelPlacement& placement) {
    if (!map_system(placement.system)) throw std::invalid_argument("world: unknown model system");
    auto& world = world_entities();
    WorldRegistry::Insertion transaction(world);
    const auto entity = catalog.place(world, placement);
    const bool station = world.try_get<StationOrbit>(entity);
    const bool spacecraft = world.try_get<FlightControl>(entity);
    const bool missile = world.try_get<MissileShape>(entity);
    const bool projectile = world.try_get<ProjectileShape>(entity);
    if (spacecraft + station + missile + projectile > 1 || (placement.station && !station)
        || (projectile && placement.munition && placement.munition->target)
        || (placement.munition.has_value() != (missile || projectile))) {
        throw std::invalid_argument("world: conflicting flight models");
    }
    if (placement.munition) {
        const auto owner_entity = world.resolve(placement.munition->owner);
        const auto* health = world.try_get<Health>(owner_entity);
        auto* location = world.try_get<Location>(owner_entity);
        if (!health || health->hit_points <= 0 || !location || (!world.try_get<FlightControl>(owner_entity) && !world.try_get<WeaponsControl>(owner_entity))
            || std::holds_alternative<InTransit>(location->value)
            || SystemAddress<false>{*location, world} != placement.system) {
            throw std::invalid_argument("world: invalid munition owner");
        }
        world.get<MunitionOwner>(entity).id = placement.munition->owner;
        if (missile) {
            auto& guidance = world.get<MissileGuidance>(entity);
            if (placement.munition->target) {
                if (guidance.type != MissileType::Homing ||
                    !track_target(world, placement.munition->owner, placement.system, placement.munition->target)) {
                    throw std::invalid_argument("world: invalid missile target");
                }
                guidance.target = placement.munition->target;
                guidance.guidance_state = GuidanceState::Tracking;
            }
            missile_list.index_registered(world, entity);
        } else {
            projectile_list.index_registered(world, entity);
        }
    } else if (spacecraft) {
        if (const auto* drives = world.try_get<ModuleIndex<WarpDriveSettings>>(entity)) {
            const auto* settings = &world.get<WarpDriveSettings>(drives->entities.front());
            auto& warp = world.get<WarpExecution>(entity);
            warp.preparation_duration = settings->nominal_preparation;
            warp.transit_duration = settings->nominal_transit;
        }
        if (world.try_get<DockingPorts>(entity)) {
            mobile_hosts.index_registered(world, entity);
            try {
                spacecraft_list.index_registered(world, entity);
            } catch (...) {
                mobile_hosts.unindex(entity);
                throw;
            }
        } else {
            spacecraft_list.index_registered(world, entity);
        }
    } else if (station) {
        if (placement.station) {
            const auto& input = *placement.station;
            const auto* system = map_system(placement.system);
            if (!find_celestial_body(*system, input.orbit_parent)) {
                throw std::invalid_argument("world: station has an invalid orbit parent");
            }
            world.get<StationOrbit>(entity) = {
                world.resolve(input.orbit_parent), input.target_orbit, input.stationkeeping, {}
            };
            if (input.stationkeeping && !valid_stationkeeping_target(placement.id)) {
                throw std::invalid_argument("world: station " + std::to_string(placement.id) + " invalid stationkeeping target");
            }
        }
        station_list.index_registered(world, entity);
    }
    transaction.commit();
}

std::uint32_t Simulation::spawn_model(ModelPlacement placement) {
    auto serial = next_entity_id;
    if (placement.id && placement.id < serial) {
        throw std::invalid_argument("world: object ID is already reserved");
    }
    if (placement.id) serial = placement.id;
    placement.id = claim_entity_id(serial);
    publish_model(*prototype_catalog, placement);
    // Включаем расчёт орбит только после успешной публикации тела.
    find_star_system(placement.system);
    next_entity_id = serial;
    return placement.id;
}

std::optional<PrototypeId> Simulation::model_of(std::uint32_t id) const {
    const auto& world = world_entities();
    const auto* ref = world.try_get<PrototypeRef>(world.resolve(id));
    if (!ref) return std::nullopt;
    return ref->id;
}

std::optional<RigidBody2D> Simulation::model_body(std::uint32_t id) const {
    const auto& world = world_entities();
    const auto entity = world.resolve(id);
    if (!world.try_get<PrototypeRef>(entity)) return std::nullopt;
    return WorldRegistry::body<true>(world, entity);
}

bool Simulation::remove_model(std::uint32_t id) {
    auto& world = world_entities();
    const auto entity = world.resolve(id);
    if (!world.try_get<PrototypeRef>(entity)) return false;
    if (agent_controller && agent_controller->references_model(id)) return false;
    if (const auto* ship = find_spacecraft(id)) {
        if (id == active_spacecraft_id || ship->docked() || ship->warp_drive.active()) return false;
        if (const auto* ports = world.try_get<DockingPorts>(entity)) {
            if (ports->docked_mass.mass > 0) return false;
            mobile_hosts.unindex(entity);
        }
        if (agent_controller) agent_controller->remove_controller(id);
        spacecraft_list.erase_if(world, [=](const auto& candidate) { return candidate.id == id; });
        coast_owners.erase(id);
        coast_pins.erase(id);
        civilian_acceleration.erase(id);
    } else if (const auto* station = find_station(id)) {
        if (std::ranges::any_of(station->ports, [](const auto& port) { return port.occupied_ship.has_value(); })
            || asteroid_field_anchors.contains(station->current_system_id)) return false;
        station_list.erase_if(world, [=](const auto& candidate) { return candidate.id == id; });
    } else if (world.try_get<MissileShape>(entity)) {
        missile_list.erase_if(world, [=](const auto& candidate) { return candidate.id == id; });
    } else if (world.try_get<ProjectileShape>(entity)) {
        projectile_list.erase_if(world, [=](const auto& candidate) { return candidate.id == id; });
    } else {
        world.destroy(entity);
    }
    return true;
}

// Удаляет неактивные объекты
void Simulation::remove_dead_entities() {
    const auto dead = [](const auto& object) { return !object.alive; };
    missile_list.erase_if(world_entities(), dead);
    projectile_list.erase_if(world_entities(), dead);
    asteroid_list.erase_if(world_entities(), dead);

    // Снимаем захват удаленных целей
    auto& world = world_entities();
    for (auto [entity, lock, address] : world.view<TargetLock, Location>()) {
        if (!lock.selected_target) continue;
        if (std::holds_alternative<InTransit>(address.value) ||
            !track_target(world, world.identity_of(entity), SystemAddress<false>{address, world}, lock.selected_target)) {
            lock.selected_target.reset();
        }
    }
}
// Выбирает оружие корабля
void Simulation::set_selected_weapon(WeaponType type) {
    if (active_spacecraft_id && active_spacecraft().supports_weapon(type)) {
        world_entities().get<WeaponsControl>(world_entities().resolve(active_spacecraft_id)).selected_weapon = type;
    }
}

// Переключает активный корабль
const Telemetry& Simulation::telemetry() const {
    static const Telemetry unavailable;
    const auto* ship = find_spacecraft(active_spacecraft_id);
    if (!ship || !ship->physically_present() || ship->docked() ||
        ship_telemetry.ship_id != ship->id || ship_telemetry.system_id != ship->current_system_id) {
        return unavailable;
    }
    return ship_telemetry;
}

void Simulation::cycle_active_spacecraft() {
    if (spacecraft_list.empty()) {
        return;
    }

    // Находим текущий корабль в списке
    const auto& ships = std::as_const(spacecraft_list);
    const auto iterator = std::find_if(
        ships.begin(),
        ships.end(),
        [&](const SpacecraftRead& ship) {
            return ship.id == active_spacecraft_id;
        }
    );
    // После последнего корабля возвращаемся к первому
    const auto next = iterator == ships.end()
        || std::next(iterator) == ships.end()
        ? ships.begin()
        : std::next(iterator);

    ship_telemetry = {};
    active_spacecraft_id = next->id;
    active_star_system_id = next->current_system_id;
}

// Возвращает активный корабль для чтения
const SpacecraftRead& Simulation::active_spacecraft() const {
    const SpacecraftRead* found = find_spacecraft(active_spacecraft_id);

    if (!found) {
        throw std::logic_error("Активный корабль не найден");
    }

    return *found;
}

// Возвращает активный корабль для изменения
SpacecraftWrite& Simulation::active_spacecraft_mutable() {
    SpacecraftWrite* found = find_spacecraft_mutable(active_spacecraft_id);

    if (!found) {
        throw std::logic_error("Активный корабль не найден");
    }

    return *found;
}

// Ищет корабль по ID для чтения
const SpacecraftRead* Simulation::find_spacecraft(std::uint32_t id) const {
    return spacecraft_list.find(world_entities().resolve(id));
}

SpacecraftWrite* Simulation::find_spacecraft_mutable(std::uint32_t id) {
    return spacecraft_list.find(world_entities().resolve(id));
}

const DockingHostRead* Simulation::find_docking_host(std::uint32_t id) const {
    const auto entity = world_entities().resolve(id);
    if (const auto* host = mobile_hosts.find(entity)) return host;
    return station_list.find(entity);
}

const OrbitalStationRead* Simulation::find_station(std::uint32_t id) const {
    return station_list.find(world_entities().resolve(id));
}

OrbitalStationWrite* Simulation::find_station_mutable(std::uint32_t id) {
    return station_list.find(world_entities().resolve(id));
}

std::optional<FlightWrite> Simulation::write_flight(std::uint32_t id) {
    auto& world = world_entities();
    const auto root = world.resolve(id);
    const auto* read = std::as_const(spacecraft_list).find(root);
    if (!read) return std::nullopt;
    return flight_state(world, root, *read);
}

std::optional<SpacecraftWrite> Simulation::write_spacecraft(std::uint32_t id) {
    return spacecraft_list.write_view(world_entities().resolve(id));
}

std::optional<OrbitalStationWrite> Simulation::write_station(std::uint32_t id) {
    const auto entity = world_entities().resolve(id);
    return station_list.write_view(entity);
}

std::optional<DockingHostWrite> Simulation::write_docking_host(std::uint32_t id) {
    const auto entity = world_entities().resolve(id);
    if (auto host = mobile_hosts.write_view(entity)) return host;
    return station_list.write_view(entity);
}

const OrbitalStationRead* Simulation::find_nearest_station(
    std::uint32_t system_id,
    const Vec2& position
) const {
    const OrbitalStationRead* nearest = nullptr;
    double nearest_distance = std::numeric_limits<double>::max();

    for (const OrbitalStationRead& station : station_list) {
        if (station.current_system_id != system_id) {
            continue;
        }

        const double distance = (station.structural_origin() - position).length();

        if (distance < nearest_distance || (nearest && distance == nearest_distance && station.id < nearest->id)) {
            nearest = &station;
            nearest_distance = distance;
        }
    }

    return nearest;
}

const MissileRead* Simulation::find_missile(std::uint32_t id) const {
    return missile_list.find(world_entities().resolve(id));
}

const AsteroidRead* Simulation::find_asteroid(std::uint32_t id) const {
    return asteroid_list.find(world_entities().resolve(id));
}

// Переключает вклад тела заданной системы, не меняя орбиту или коллайдеры.
bool Simulation::toggle_gravity_source(std::uint32_t system_id, std::uint32_t body_id) {
    const auto* system = find_star_system(system_id);
    if (!system || !find_celestial_body(*system, body_id)) return false;
    bool enabled = disabled_gravity_sources.erase(body_id) != 0;
    if (!enabled) disabled_gravity_sources.insert(body_id);
    return true;
}

// Переключает коррекцию орбиты
bool Simulation::toggle_stationkeeping(std::uint32_t station_id) {
    auto* station = world_entities().try_get<StationOrbit>(world_entities().resolve(station_id));

    if (!station) {
        return false;
    }

    if (!station->stationkeeping_enabled && !valid_stationkeeping_target(station_id)) return false;
    station->stationkeeping_enabled = !station->stationkeeping_enabled;
    return station->stationkeeping_enabled;
}

bool Simulation::stationkeeping_enabled(std::uint32_t station_id) const {
    const OrbitalStationRead* station = find_station(station_id);
    return station && station->stationkeeping_enabled;
}
// Добавляет графическое событие
// Проверяет ссылки и системную принадлежность начального мира
void Simulation::validate_world() const {
    std::unordered_set<std::uint32_t> ids;
    const auto require_unique_id = [&](std::uint32_t id, const char* object_name) {
        if (id == 0 || !ids.insert(id).second) {
            throw std::logic_error(std::string("Некорректный ID объекта: ") + object_name);
        }
    };

    for (const WorldGalaxy& galaxy : universe_state.galaxies) {
        require_unique_id(galaxy.id, "galaxy");

        for (const WorldSystem& system : galaxy.star_systems) {
            require_unique_id(system.id, "star system");

            for (const CelestialRead& body : system.celestial_bodies) {
                require_unique_id(body.id, "celestial body");

                if (body.parent_body_id
                    && !find_celestial_body(system, *body.parent_body_id)) {
                    throw std::logic_error("Небесное тело ссылается на чужого родителя");
                }
            }

            for (const BeaconRead& beacon : system.navigation_beacons) {
                require_unique_id(beacon.id, "navigation beacon");

                if (!find_celestial_body(system, beacon.parent_body_id)) {
                    throw std::logic_error("Маяк ссылается на тело другой системы");
                }
            }
        }
    }

    for (const RouteNode& node : route_graph().nodes()) {
        require_unique_id(node.id, "route node");

        if (!find_beacon(node.beacon_id)) {
            throw std::logic_error("Узел графа ссылается на отсутствующий маяк");
        }
    }

    for (const RouteEdge& edge : route_graph().edges()) {
        if (!route_graph().find_node(edge.from_node_id)
            || !route_graph().find_node(edge.to_node_id)) {
            throw std::logic_error("Ребро графа ссылается на отсутствующий узел");
        }
    }

    for (const OrbitalStationRead& station : station_list) {
        require_unique_id(station.id, "orbital station");

        const WorldSystem* system = find_star_system(station.current_system_id);

        if (!system || (station.orbit_parent_body_id && !find_celestial_body(*system, station.orbit_parent_body_id))) {
            throw std::logic_error("Station has an invalid system or orbit parent");
        }
    }

    for (const SpacecraftRead& ship : spacecraft_list) {
        require_unique_id(ship.id, "spacecraft");

        if (!find_star_system(ship.current_system_id)) {
            throw std::logic_error("Корабль находится в отсутствующей системе");
        }
    }

    for (const AsteroidRead& asteroid : std::as_const(asteroid_list)) {
        require_unique_id(asteroid.id, "asteroid");

        const WorldSystem* system = find_star_system(asteroid.current_system_id);

        if (!system) {
            throw std::logic_error("Астероид находится в отсутствующей системе");
        }

        if (asteroid.motion == AsteroidMotion::Static
            && !find_celestial_body(*system, asteroid.orbit_parent_body_id)) {
            throw std::logic_error("Статический астероид не имеет тела орбиты");
        }
    }

    std::unordered_set<std::uint32_t> gates;
    for (const auto& edge : route_graph().edges()) {
        for (auto gate : {edge.departure_gate_id, edge.arrival_gate_id})
            if (gate && gates.insert(gate).second) require_unique_id(gate, "gate");
    }

    if (!find_star_system(active_star_system_id)
        || (active_spacecraft_id && !active_pilot())) {
        throw std::logic_error("Активная система или корабль не существуют");
    }
}

void Simulation::push_event(
    SimulationEventType type,
    std::uint32_t system_id,
    const sim::Vec2& position,
    const sim::Vec2& velocity,
    std::uint32_t entity_id
) {
    // Ограничиваем очередь, чтобы она не росла бесконечно
    if (event_queue.size() >= 1'024) {
        event_queue.erase(event_queue.begin());
    }

    event_queue.push_back({type, system_id, position, velocity, entity_id});
    if (type == SimulationEventType::AsteroidDestroyed) ++asteroid_destructions;
}

// Возвращает накопленные события
std::vector<SimulationEvent> Simulation::consume_events() {
    std::vector<SimulationEvent> result;
    result.swap(event_queue);
    return result;
}

// Возвращает новый ID объекта
bool Simulation::has_entity_ids(std::uint32_t next, std::uint32_t count) noexcept {
    return next != 0 && count <= std::numeric_limits<std::uint32_t>::max() - next;
}

std::uint32_t Simulation::claim_entity_id(std::uint32_t& next) {
    if (!has_entity_ids(next)) {
        throw std::overflow_error("world: entity ID range exhausted");
    }
    return next++;
}

std::uint32_t Simulation::next_id() {
    return claim_entity_id(next_entity_id);
}

} // namespace sim
