#pragma once

#include "sim/world/definition.hpp"
#include "sim/flight/telemetry.hpp"
#include "sim/events.hpp"
#include "sim/physics/constants.hpp"
#include "sim/physics/gravity_source.hpp"
#include "sim/world/orbital_motion.hpp"
#include "sim/navigation/route_planner.hpp"
#include "sim/event_scheduler.hpp"
#include "sim/simulation_clock.hpp"
#include "factions/influence.hpp"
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
struct WorldState {
    factions::Diplomacy faction_diplomacy;
    factions::Permits passage_permits;
    std::map<std::uint32_t, factions::FactionId> ship_factions;
    std::map<std::uint32_t, factions::FactionId> system_controllers;
    std::map<std::uint32_t, factions::AccessRule> gate_policies;
    std::map<std::uint32_t, factions::AccessRule> edge_policies;
    std::map<std::uint32_t, factions::AccessRule> station_policies;
    std::uint64_t session_generation_value{};
    std::uint32_t seed_value{42}; // Seed текущей симуляции
    bool replenish_station_fields{};
    std::map<std::uint32_t, std::uint32_t> asteroid_field_anchors;
    std::map<std::uint32_t, std::mt19937> asteroid_streams;
    std::mt19937 random_generator; // Детерминированный генератор случайных чисел
    std::uint32_t next_entity_id{1};
    std::uint32_t active_spacecraft_id{0};
    std::uint32_t active_star_system_id{0};
    std::uint64_t warp_request_sequence{};
    std::uint64_t warp_transit_sequence{};
    SimulationClock clock;
    EventScheduler scheduler;
    bool isolated_coasting{};
    std::uint64_t coast_work{};
    std::set<std::uint32_t> coast_owners;
    std::set<std::uint32_t> coast_pins;
    std::vector<std::uint32_t> coast_wakeups;
    std::vector<std::uint32_t> warp_work;
    std::map<std::uint32_t, std::size_t> spacecraft_indices;
    std::map<std::uint32_t, std::pair<Vec2, double>> civilian_acceleration;
    double last_time_step{constants::fixed_time_step}; // Последний физический шаг, с
    int score_value{0};
    struct SystemPosition {
        std::size_t galaxy;
        std::size_t system;
    };

    struct BeaconPosition {
        SystemPosition system;
        std::size_t beacon;
    };

    struct WorldLookup {
        std::unordered_map<std::uint32_t, SystemPosition> systems;
        std::unordered_map<std::uint32_t, BeaconPosition> beacons;
        std::unordered_map<std::uint32_t, std::vector<BodyOrbitStep>> orbit_orders;
    };

    Universe universe_state;
    WorldLookup world_lookup;
    OrbitalMotionSystem orbital_motion;
    RoutePlanner route_planner;
    std::vector<Spacecraft> spacecraft_list;
    std::vector<OrbitalStation> station_list;
    std::vector<Missile> missile_list;
    std::vector<Projectile> projectile_list;
    std::vector<Asteroid> asteroid_list;
    std::set<std::uint32_t> disabled_gravity_sources;
    Telemetry ship_telemetry;
    std::vector<SimulationEvent> event_queue;
    std::optional<CircularPairDefinition> circular_pair;
    double pair_angular_velocity{};
};

} // namespace sim
