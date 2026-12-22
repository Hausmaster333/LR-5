#pragma once

struct ApplicationTransitTest;
struct SimulationTravelTestAccess;
namespace sim { struct AgentRouteTestAccess; }

#include "sim/world/state.hpp"
#include "sim/world/region.hpp"
#include "sim/physics/constants.hpp"
#include "sim/physics/collision_geometry.hpp"
#include "sim/physics/gravity_source.hpp"
#include "sim/world/orbital_motion.hpp"
#include "factions/influence.hpp"

#include "sim/flight/spacecraft.hpp"
#include "sim/flight/telemetry.hpp"
#include "sim/events.hpp"
#include "sim/world/asteroid.hpp"
#include "sim/world/universe.hpp"
#include "sim/event_scheduler.hpp"
#include "sim/navigation/route_planner.hpp"
#include "sim/flight/station.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <unordered_map>
#include <vector>

namespace worldgen { struct World; }

namespace sim {

class HierarchicalNavigation;
struct HierarchyResult;

// Управляет всеми объектами, физическими шагами и игровыми действиями.
class Simulation : private WorldState {
    public:
        explicit Simulation(WorldDefinition definition, std::uint32_t seed = 42);
        void reset(WorldDefinition definition, std::uint32_t seed);
        // Снимок независим; живой объект с привязками заменяется только через reset.
        Simulation(const Simulation&) = default;
        Simulation& operator=(const Simulation&) = delete;
        Simulation& operator=(Simulation&&) = delete;

        std::uint64_t session_generation() const noexcept { return session_generation_value; }
        bool queue_civilian_acceleration(std::uint32_t ship_id, Vec2 acceleration, double reserve);
        void step(double time_step, const ControlState& controls); // Шаг симуляции
        FireResult try_fire(WeaponType type); // Применяет выбранный класс оружия активного корабля.
        // Переключает стыковку или мягкий захват активного корабля
        DockingResult try_toggle_docking();
        DockingResult try_toggle_docking_for_ship(std::uint32_t ship_id,
            std::optional<std::uint32_t> station_id = {}, bool bounded_approach = false);

        TargetSelectionResult select_target(const Vec2& world_position, double radius);
        TargetSelectionResult select_target(std::uint32_t target_id);

        // Явная настройка сценария; наблюдатель не управляет физическим полем.
        void enable_isolated_coasting(bool enabled) noexcept { isolated_coasting = enabled; }
        const std::vector<std::uint32_t>& coast_promotions() const noexcept { return coast_wakeups; }
        void pin_coast_detail(std::uint32_t ship, bool pin);
        bool coasting(std::uint32_t ship) const noexcept { return coast_owners.contains(ship); }
        std::uint64_t coast_steps() const noexcept { return coast_work; }
        // Возвращает стабильный ID; добавление может инвалидировать ссылки на вектор тел.
        struct CivilianLoadout {
            std::vector<Engine> engines;
            std::uint64_t cargo_capacity_lots{};
        };
        std::uint32_t add_civilian_coaster(std::uint32_t system, double radius, double phase);
        std::uint32_t add_civilian_coaster(std::uint32_t system, double radius, double phase, CivilianLoadout loadout);

        void enable_station_asteroid_fields(bool enabled) noexcept {
            replenish_station_fields = enabled;
        }

        void clear_target();
        bool toggle_gravity_source(std::uint32_t body_id);
        bool toggle_stationkeeping(std::uint32_t station_id);
        void cycle_active_spacecraft();

        // Вычисляет гравитационное ускорение в точке в текущее время
        Vec2 gravity_acceleration_at(const Vec2& position) const;
        std::optional<Vec2> gravity_contribution_at(std::uint32_t system, std::uint32_t source,
            const Vec2& position) const;

        // Возвращает вектор локальной круговой орбитальной скорости
        Vec2 circular_orbit_velocity_at(const Vec2& position) const;
        Vec2 circular_orbit_velocity_at(
            std::uint32_t system_id,
            const Vec2& position
        ) const;
        OrbitalElements orbital_elements(const RigidBody2D& body) const;

        const std::vector<Spacecraft>& spacecrafts() const { return spacecraft_list; }

        const Spacecraft& active_spacecraft() const;

        const Spacecraft* find_spacecraft(std::uint32_t id) const;

        std::uint32_t active_spacecraft_id_value() const { return active_spacecraft_id; }

        const std::vector<OrbitalStation>& stations() const { return station_list; }
        const OrbitalStation* find_station(std::uint32_t id) const;
        const OrbitalStation* find_nearest_station(
            std::uint32_t system_id,
            const Vec2& position
        ) const;

        const std::vector<Missile>& missiles() const { return missile_list; }
        const std::vector<Projectile>& projectiles() const { return projectile_list; }
        const std::vector<Asteroid>& asteroids() const { return asteroid_list; }
        std::optional<GravitySource> gravity_source(std::uint32_t system, std::uint32_t body) const;
        const Telemetry& telemetry() const;

        // Забирает накопленные события и очищает очередь
        std::vector<SimulationEvent> consume_events();

        DockingSolution docking_solution() const;
        bool suitable_port_exists(std::uint32_t ship_id, std::uint32_t station_id) const;
        bool suitable_port_free(std::uint32_t ship_id, std::uint32_t station_id) const;

        std::optional<std::uint32_t> selected_target() const { return active_spacecraft().selected_target; }
        WeaponType selected_weapon() const { return active_spacecraft().selected_weapon; }

        void set_selected_weapon(WeaponType type);
        std::uint32_t seed() const { return seed_value; }
        int score() const { return score_value; }
        double time() const { return clock.time(); }
        SimTick tick() const noexcept { return clock.tick(); }

        bool stationkeeping_enabled(std::uint32_t station_id) const;

        const Missile* find_missile(std::uint32_t id) const;

        double selected_target_distance() const; // Возвращает расстояние до выбранной цели, м
        bool selected_target_in_range() const;

        const Universe& universe() const { return universe_state; }
        const StarSystem& active_star_system() const;
        std::uint32_t active_star_system_id_value() const { return active_star_system_id; }
        const RouteGraph& route_graph() const;
        struct GeneratedSystemRef {
            spatial::Id source_id;
            std::uint32_t system_id;
            std::uint32_t beacon_id;
        };
        std::vector<GeneratedSystemRef> install_generated_region(const worldgen::World& region,
            GeneratedRegionProfile profile = {}, std::span<const GeneratedRegionEntry> entries = {});
        RoutePreviewResult preview_free_warp(std::uint32_t target, worldgen::FreeWarpProfile profile) const;
        RoutePreviewResult preview_hybrid_warp(std::uint32_t target, worldgen::HybridProfile profile) const;
        bool set_warp_edge_status(graph::EdgeId id, bool open, bool allowed);
        bool cancel_warp_route();
        bool cancel_warp_route_for_ship(std::uint32_t ship_id);
        const Route* active_route() const;
        const NavigationBeacon* find_beacon(std::uint32_t beacon_id) const;
        const StarSystem* find_star_system(std::uint32_t system_id) const;
        const StarSystem* find_star_system_for_beacon(std::uint32_t beacon_id) const;
        const Galaxy* find_galaxy_for_system(std::uint32_t system_id) const;
        const Galaxy* find_galaxy_for_beacon(std::uint32_t beacon_id) const;
        const NavigationBeacon* find_nearest_beacon(const Vec2& position, double radius) const;
        RoutePreviewResult preview_warp_routes_to_beacon(
            std::uint32_t target_beacon_id,
            RouteCostMode mode = RouteCostMode::Balanced
        ) const;
        WarpCommandResult start_warp_route(const Route& route);
        WarpCommandResult start_warp_route_for_ship(std::uint32_t ship_id, const Route& route,
            bool automatic_replan = true);
        RoutePreviewResult preview_known_routes_for_ship(
            std::uint32_t ship_id, std::uint32_t source_beacon_id, std::uint32_t target_beacon_id,
            const RouteGraph& known, travel::Resources resources,
            RouteCostMode mode = RouteCostMode::Balanced, search::SearchLimits limits = {},
            std::size_t maximum_routes = 3, bool conservative = false
        ) const;

        RoutePreviewResult preview_known_hybrid_for_ship(
            std::uint32_t ship_id, std::uint32_t from, std::uint32_t to,
            const RouteGraph& known, travel::Resources resources,
            worldgen::HybridProfile profile, search::SearchLimits limits
        ) const;

        factions::Diplomacy& diplomacy() noexcept { return faction_diplomacy; }
        factions::Permits& faction_permits() noexcept { return passage_permits; }
        std::optional<factions::FactionId> ship_faction(std::uint32_t ship) const;
        RoutePreviewResult preview_hierarchical_for_ship(std::uint32_t ship, std::uint32_t from,
            std::uint32_t to, HierarchicalNavigation& hierarchy, HierarchyResult* diagnostics = nullptr,
            std::optional<travel::Resources> reserve = std::nullopt) const;
        void set_ship_faction(std::uint32_t ship, factions::FactionId faction);
        void set_edge_policy(graph::EdgeId edge, factions::AccessRule rule);
        void set_gate_policy(std::uint32_t gate, factions::AccessRule rule);
        void set_station_policy(std::uint32_t station, factions::AccessRule rule);
        void set_system_controller(std::uint32_t system, factions::FactionId faction);
        std::optional<factions::FactionId> gate_owner(const RouteEdge& edge) const;
        std::optional<factions::FactionId> system_controller(std::uint32_t system) const;
        bool edge_access_for_ship(std::uint32_t ship, const RouteEdge& edge) const;
        bool station_access_for_ship(std::uint32_t ship, std::uint32_t station) const;
        factions::InfluenceField faction_influence(std::span<const factions::InfluenceSource> sources, double lambda) const;
        double edge_risk_for_ship(std::uint32_t ship, const RouteEdge& edge) const;

    private:
        friend struct ::ApplicationTransitTest;
        friend struct ::SimulationTravelTestAccess;
        friend struct AgentRouteTestAccess;
        friend struct WorldGeometryFixture;
        friend class AgentSimulation;

        RouteGraph live_navigation_for_ship(std::uint32_t ship) const;

        // Ограничивает длину вектора без изменения его направления
        static Vec2 limited(const Vec2& value, double maximum_length);
        // Возвращает угол направления относительно мировой оси X
        static double angle_of(const Vec2& direction);
        // Предсказывает положение тела для второй оценки гравитации
        static Vec2 predicted_position(const RigidBody2D& body, double time_step, const Vec2& gravity_before);

        Vec2 gravity_acceleration_for_system_at_time(
            std::uint32_t system_id,
            const Vec2& position,
            double time
        ) const;
        Vec2 gravity_acceleration_from_body_at_time(
            std::uint32_t system_id,
            std::uint32_t body_id,
            const Vec2& position,
            double time
        ) const;
        Vec2 circular_orbit_velocity_for_system_at(
            std::uint32_t system_id,
            const Vec2& position
        ) const;
        Vec2 physical_celestial_position_at(
            std::uint32_t system_id,
            std::uint32_t body_id,
            double time
        ) const;
        Vec2 physical_celestial_velocity_at(
            std::uint32_t system_id,
            std::uint32_t body_id,
            double time
        ) const;
        const CelestialBody* dominant_celestial_body_at(
            std::uint32_t system_id,
            const Vec2& position,
            double time
        ) const;
        OrbitalElements orbital_elements_for_system(
            const RigidBody2D& body,
            std::uint32_t system_id
        ) const;
        OrbitalElements orbital_elements_relative_to(
            const RigidBody2D& body,
            std::uint32_t system_id,
            std::uint32_t parent_body_id
        ) const;
        StarSystem* find_star_system_mutable(std::uint32_t system_id);

        void validate_circular_pair();

        void update_universe();
        void update_warp_drives(SimTick target_tick);
        void collect_warp_phase_work(std::vector<Spacecraft*>& pending);
        void process_warp_boundary(std::vector<Spacecraft*>& pending);
        void activate_warp_work(std::uint32_t ship_id);
        void update_warp_drive(Spacecraft& ship);

        void maintain_station_asteroid_fields();
        void replenish_asteroids(const OrbitalStation& station, const StarSystem& system, std::mt19937& rng, bool initial);
        void validate_field_profile(const OrbitalStation& station, const StarSystem& system) const;
        void spawn_asteroid(
            std::uint32_t system_id,
            AsteroidMotion motion,
            const Vec2& anchor,
            double minimum_distance,
            double maximum_distance,
            std::mt19937& rng
        );

        void update_stations(double time_step);
        void update_spacecrafts(double time_step, const ControlState& controls);
        void resolve_docking_assists();

        void update_spacecraft(Spacecraft& ship, double time_step, const ControlState& controls);

        void configure_engine_controls(Spacecraft& ship, double time_step, const ControlState& controls);

        void apply_docking_assist(Spacecraft& ship); // Прикладывает силы и момент контроллера мягкой стыковки
        void apply_engine_forces(Spacecraft& ship, double time_step);

        void update_active_telemetry(const Spacecraft& ship, const Vec2& gravity_before);
        void update_spacecraft_timers(Spacecraft& ship, double time_step);
        void update_turrets(double time_step, Spacecraft& ship);
        void update_turret(double time_step, const Spacecraft& ship, const Asteroid* target,
            GunTurret& turret) const;
        void update_missiles(double time_step);
        void update_missile(Missile& missile, double time_step);

        // Рассчитывает направление и долю тяги системы наведения
        double guidance_throttle(Missile& missile, double time_step, const Vec2& missile_gravity);

        void update_projectiles(double time_step);
        void update_asteroids(double time_step);
        bool sample_static_asteroid(Asteroid& asteroid, double time) const;
        void update_docked_ships();
        void cancel_docking_assist(std::uint32_t ship_id);
        std::optional<bool> apply_station_service(std::uint32_t ship_id, std::uint32_t station_id,
            bool refuel, std::uint64_t amount);

        Spacecraft& active_spacecraft_mutable();
        Spacecraft* find_spacecraft_mutable(std::uint32_t id);
        OrbitalStation* find_station_mutable(std::uint32_t id);
        static void validate_passive_engines(const Spacecraft& ship);
        static void validate_spacecraft_pose(const Spacecraft& ship);
        bool valid_stationkeeping_target(const OrbitalStation& station) const;
        void apply_stationkeeping(OrbitalStation& station, double time_step);
        void apply_station_attitude_control(OrbitalStation& station, double time_step);
        void update_station_composite_properties(
            OrbitalStation& station,
            bool preserve_center_of_mass
        );
        void resolve_collisions();
        void resolve_spacecraft_asteroid_collisions();
        void resolve_projectile_spacecraft_collisions();
        void resolve_spacecraft_station_collisions();
        void resolve_station_collisions();
        void resolve_shield_boundary_collisions();
        void resolve_station_structure_collisions();
        bool asteroid_hits_station_structure(
            const OrbitalStation& station,
            const Asteroid& asteroid
        ) const;
        void resolve_celestial_collisions();
        void remove_dead_entities();

        FireResult fire_missile(Spacecraft& ship, MissileType type);
        FireResult fire_railgun(Spacecraft& ship);

        bool target_exists(std::uint32_t id) const;

        const Asteroid* find_asteroid(std::uint32_t id) const;

        DockClass required_dock_class(const Spacecraft& ship) const;
        bool fits_port(const Spacecraft& ship, const DockingPort& port) const;
        DockingSolution docking_solution_for(const Spacecraft& ship,
            std::optional<std::uint32_t> station_id = {}) const;

        bool docking_port_reserved_by_other(
            const DockingReference& reference,
            std::uint32_t ship_id
        ) const;

        bool collider_in_docking_corridor(
            const OrbitalStation& station,
            const Spacecraft& ship,
            const CircleCollider& collider,
            const Vec2& world_center
        ) const;

        void latch_spacecraft(Spacecraft& ship, const DockingReference& reference); // Объединяет корабль со станцией с сохранением импульсов
        void unlatch_spacecraft(
            Spacecraft& ship,
            OrbitalStation& station,
            DockingPort& port
        ); // Разделяет корабль и станцию равными противоположными импульсами
        void damage_spacecraft(Spacecraft& ship, double damage, const Vec2& impact_position); // Уменьшает прочность и создаёт событие уничтожения

        Vec2 point_velocity(const RigidBody2D& body, const Vec2& world_point) const;
        Vec2 station_point_velocity(
            const OrbitalStation& station,
            const Vec2& world_point
        ) const;
        BodyOrbitSample sample_pair_body(std::uint32_t body_id, double time) const;
        Vec2 celestial_position_at(std::uint32_t body_id, double time) const;
        Vec2 celestial_velocity_at(std::uint32_t body_id, double time) const;
        Vec2 celestial_position_in_system_at(
            const StarSystem& system,
            std::uint32_t body_id,
            double time
        ) const;
        Vec2 celestial_velocity_in_system_at(
            const StarSystem& system,
            std::uint32_t body_id,
            double time
        ) const;
        const RouteNode* route_node_for_beacon(std::uint32_t beacon_id) const;
        bool route_is_valid(const Route& route) const;
        RoutePreviewResult plan_hybrid_warp(const Spacecraft& ship, std::uint32_t from,
            std::uint32_t to, worldgen::HybridProfile profile,
            const RouteGraph* knowledge = nullptr, std::optional<travel::Resources> available = {},
            search::SearchLimits limits = {.max_expansions = 20000}) const;
        std::optional<worldgen::FreeWarpLeg> free_warp_quote(
            const Spacecraft& ship, std::uint32_t from, std::uint32_t to, worldgen::FreeWarpProfile profile,
            std::optional<travel::Resources> available = {}) const;
        bool route_edge_available(const RouteEdge& edge) const;
        void validate_world() const;
        struct WarpAdmission {
            WarpIssue issue{WarpIssue::None};
            std::optional<travel::Quote> quote;
            std::uint32_t gate{};
        };
        WarpAdmission check_warp_admission(const Spacecraft& ship, const Route& route, std::size_t leg,
            bool departure_only = false) const;
        bool warp_exit_clear(const Spacecraft& ship, const StarSystem& system, Vec2 exit, double angle) const;
        bool execute_warp_segment(Spacecraft& ship);

        void push_event(
            SimulationEventType type,
            std::uint32_t system_id,
            const Vec2& position,
            const Vec2& velocity,
            std::uint32_t entity_id
        );

        static bool has_entity_ids(std::uint32_t next, std::uint32_t count = 1) noexcept;
        static std::uint32_t claim_entity_id(std::uint32_t& next);
        std::uint32_t next_id();

        struct EmptySession {};
        explicit Simulation(EmptySession) {}
        void load_definition(WorldDefinition definition, std::uint32_t seed);
        void publish_session(Simulation& candidate);
        // Храним позиции, а не указатели во вложенные векторы мира.
        void update_isolated_coast_owners(double time_step);
        bool step_isolated_coast(Spacecraft& ship, double time_step);
        static WorldLookup build_world_lookup(const Universe& universe);
        const StarSystem& system_at(SystemPosition position) const;

};

} // namespace sim
