#pragma once

#include "sim/world/definition.hpp"
#include "sim/flight/flight_objects.hpp"
#include "sim/world/celestial_objects.hpp"
#include "sim/flight/telemetry.hpp"
#include "sim/events.hpp"
#include "sim/physics/constants.hpp"
#include "sim/physics/gravity_source.hpp"
#include "sim/world/orbital_motion.hpp"
#include "sim/navigation/route_planner.hpp"
#include "sim/event_scheduler.hpp"
#include "sim/simulation_clock.hpp"
#include "factions/influence.hpp"
#include "spatial/index.hpp"
#include <cstddef>
#include <cstdint>
#include <map>
#include <random>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace sim {

// Один владелец изменяемых данных сессии; связи индексов позиционные.
class AgentSimulation;

struct WorldData {
    factions::Diplomacy faction_diplomacy;
    factions::Permits passage_permits;
    std::map<std::uint32_t, factions::FactionId> system_controllers;
    std::map<std::uint32_t, factions::AccessRule> edge_policies;
    std::uint64_t session_generation_value{};
    std::uint32_t seed_value{42}; // Seed текущей симуляции
    bool replenish_station_fields{};
    AgentSimulation* agent_controller{};
    std::map<std::uint32_t, std::uint32_t> asteroid_field_anchors;
    std::map<std::uint32_t, std::mt19937> asteroid_streams;
    std::mt19937 random_generator; // Детерминированный генератор случайных чисел
    std::uint32_t next_entity_id{1};
    std::uint32_t active_spacecraft_id{0};
    std::uint32_t active_star_system_id{0};
    std::uint64_t warp_transit_sequence{};
    SimulationClock clock;
    EventScheduler scheduler;
    bool isolated_coasting{};
    std::uint64_t coast_work{};
    std::set<std::uint32_t> coast_owners;
    std::set<std::uint32_t> coast_pins;
    std::vector<std::uint32_t> coast_wakeups;
    std::vector<std::uint32_t> warp_work;
    std::map<std::uint32_t, std::pair<Vec2, double>> civilian_acceleration;
    double last_time_step{constants::fixed_time_step}; // Последний физический шаг, с
    std::uint64_t asteroid_destructions{};
    struct SystemPosition {
        std::size_t galaxy;
        std::size_t system;
    };

    struct BeaconPosition {
        SystemPosition system;
        std::size_t beacon;
    };

    struct OrbitPrediction {
        double time{};
        std::vector<Vec2> positions;
    };

    struct WorldLookup {
        std::unordered_map<std::uint32_t, SystemPosition> systems;
        std::vector<spatial::KdTree> system_indices;
        mutable std::unordered_map<std::uint32_t, OrbitPrediction> predicted;
        std::unordered_map<std::uint32_t, BeaconPosition> beacons;
        std::unordered_map<std::uint32_t, std::vector<BodyOrbitStep>> orbit_orders;
    };

    WorldLookup world_lookup;
    // Получившая живую ссылку система остаётся активной до конца сессии.
    class OrbitSchedule {
        private:
            std::set<std::uint32_t> deferred;
            std::vector<SystemPosition> live;
            double previous{};
            double published{};

        public:
            void initialize(const WorldUniverse& universe, const WorldLookup& lookup,
                            std::uint32_t active, const std::optional<CircularPairDefinition>& pair);
            WorldSystem& observe(WorldUniverse& universe, const WorldLookup& lookup, SystemPosition position);
            const WorldGalaxy& observe_galaxy(WorldUniverse& universe, const WorldLookup& lookup, std::size_t index);
            double published_time() const noexcept { return published; }
            std::size_t pending() const noexcept { return deferred.size(); }
            const auto& active_systems() const noexcept { return live; }
            void append(SystemPosition position) {
                if (pending()) live.push_back(position);
            }
            void publish(double time) noexcept {
                previous = published;
                published = time;
            }
    };

    mutable OrbitSchedule orbits;
    OrbitalMotionSystem orbital_motion;
    RoutePlanner route_planner;
    std::set<std::uint32_t> disabled_gravity_sources;
    Telemetry ship_telemetry;
    std::vector<SimulationEvent> event_queue;
    std::optional<CircularPairDefinition> circular_pair;
    double pair_angular_velocity{};
    std::shared_ptr<PrototypeCatalog> prototype_catalog = std::make_shared<PrototypeCatalog>();
    struct CivilianModel {
        std::vector<Engine> engines;
        std::uint64_t cargo_capacity{};
        PrototypeId model;
    };
    std::vector<CivilianModel> civilian_models;
};

struct WorldState : WorldData {
    WorldState() = default;
    WorldState(WorldState&&) noexcept = default;
    WorldState& operator=(WorldState&&) noexcept = default;
    WorldState(const WorldState& other)
        : WorldData(other), world_registry(std::make_unique<WorldRegistry>(other.world_entities())),
          universe_state(world_entities(), other.universe_state) {
        prototype_catalog = other.prototype_catalog->snapshot();
        spacecraft_list.restore(world_entities(), other.spacecraft_list);
        station_list.restore(world_entities(), other.station_list);
        mobile_hosts.restore(world_entities(), other.mobile_hosts);
        missile_list.restore(world_entities(), other.missile_list);
        projectile_list.restore(world_entities(), other.projectile_list);
        asteroid_list.restore(world_entities(), other.asteroid_list);
    }

    WorldRegistry& world_entities() noexcept { return *world_registry; }
    const WorldRegistry& world_entities() const noexcept { return *world_registry; }

    private:
        std::unique_ptr<WorldRegistry> world_registry = std::make_unique<WorldRegistry>();

    public:
    mutable WorldUniverse universe_state;
    ObjectCollection<Spacecraft, SpacecraftView> spacecraft_list;
    ObjectCollection<OrbitalStation, OrbitalStationView> station_list;
    ObjectCollection<DockingPorts, DockingHostView> mobile_hosts;
    ObjectCollection<Missile, MissileView> missile_list;
    ObjectCollection<Projectile, ProjectileView> projectile_list;
    ObjectCollection<Asteroid, AsteroidView> asteroid_list;
};

} // namespace sim
