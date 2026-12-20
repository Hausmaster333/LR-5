#pragma once

struct ApplicationTransitTest;
struct SimulationTravelTestAccess;
namespace sim { struct AgentRouteTestAccess; }

#include "factions/influence.hpp"

#include "sim/Entities.hpp"
#include "sim/event_scheduler.hpp"
#include "sim/Navigation.hpp"
#include "sim/Station.hpp"

#include <map>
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
class Simulation {
    friend struct ::ApplicationTransitTest;
    friend struct ::SimulationTravelTestAccess;
    friend struct AgentRouteTestAccess;
public:
    Simulation(std::uint32_t seed = 42);

    void reset(std::uint32_t seed); // Сброс симуляции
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
    std::uint32_t add_civilian_coaster(std::uint32_t system, double radius, double phase);

    void enable_station_asteroid_fields(bool enabled) noexcept {
        replenish_station_fields = enabled;
    }

    void clear_target();
    void toggle_pan_gravity();
    bool toggle_stationkeeping(std::uint32_t station_id);
    void cycle_active_spacecraft();

    // Вычисляет гравитационное ускорение в точке в текущее время
    Vec2 gravity_acceleration_at(const Vec2& position, bool include_saturn = true, bool include_pan = true ) const;

    // Возвращает вектор локальной круговой орбитальной скорости
    Vec2 circular_orbit_velocity_at(const Vec2& position) const;
    Vec2 circular_orbit_velocity_at(
        std::uint32_t system_id,
        const Vec2& position
    ) const;
    OrbitalElements orbital_elements(const RigidBody2D& body) const;

    const std::vector<Spacecraft>& spacecrafts() const { return spacecraft_list; }

    const Spacecraft& active_spacecraft() const;
    Spacecraft& active_spacecraft();

    const Spacecraft* find_spacecraft(std::uint32_t id) const;
    Spacecraft* find_spacecraft(std::uint32_t id);

    std::uint32_t active_spacecraft_id_value() const { return active_spacecraft_id; }

    const std::vector<OrbitalStation>& stations() const { return station_list; }
    std::vector<OrbitalStation>& stations() { return station_list; }
    const OrbitalStation& solar_station() const;
    OrbitalStation& solar_station();
    const OrbitalStation* find_station(std::uint32_t id) const;
    OrbitalStation* find_station(std::uint32_t id);
    const OrbitalStation* find_nearest_station(
        std::uint32_t system_id,
        const Vec2& position
    ) const;

    const std::vector<Missile>& missiles() const { return missile_list; }
    const std::vector<Projectile>& projectiles() const { return projectile_list; }
    const std::vector<Asteroid>& asteroids() const { return asteroid_list; }
    std::vector<Asteroid>& asteroids() { return asteroid_list; }
    const std::vector<GravitySource>& gravity_sources_value() const { return gravity_sources; }
    const Telemetry& telemetry() const { return ship_telemetry; }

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
    double time() const { return simulation_time; }
    SimTick tick() const noexcept { return sim_tick; }

    bool stationkeeping_enabled(std::uint32_t station_id) const;

    const Missile* find_missile(std::uint32_t id) const;

    double selected_target_distance() const; // Возвращает расстояние до выбранной цели, м
    bool selected_target_in_range() const;

    const Universe& universe() const { return universe_state; }
    const StarSystem& solar_system() const;
    const StarSystem& active_star_system() const;
    std::uint32_t active_star_system_id_value() const { return active_star_system_id; }
    const RouteGraph& route_graph() const;
    struct GeneratedSystemRef {
        spatial::Id source_id;
        std::uint32_t system_id;
        std::uint32_t beacon_id;
    };
    std::vector<GeneratedSystemRef> install_generated_region(const worldgen::World& region);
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
    factions::Diplomacy faction_diplomacy;
    factions::Permits passage_permits;
    std::map<std::uint32_t, factions::FactionId> ship_factions;
    std::map<std::uint32_t, factions::FactionId> system_controllers;
    std::map<std::uint32_t, factions::AccessRule> gate_policies;
    std::map<std::uint32_t, factions::AccessRule> edge_policies;
    std::map<std::uint32_t, factions::AccessRule> station_policies;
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

    void initialize_gravity_sources();
    void initialize_universe();
    void initialize_solar_system(Galaxy& galaxy);
    void initialize_trappist_system(Galaxy& galaxy);
    void initialize_andromeda_system(Galaxy& galaxy);
    void initialize_navigation_graph(Universe& universe);
    void initialize_stations();
    OrbitalStation create_station(
        StationClass station_class,
        std::uint32_t system_id,
        std::uint32_t parent_body_id,
        const Orbit& orbit
    );
    void initialize_spacecrafts();
    void initialize_interceptor();
    void initialize_medium_cruiser();
    void initialize_heavy_battleship();
    void initialize_trappist_cruiser();
    void initialize_andromeda_battleship();

    void update_gravity_sources(); // Обновляет барицентрические положения Сатурна и Пана
    void update_universe();
    void update_warp_drives(SimTick target_tick);
    void activate_warp_work(std::uint32_t ship_id);
    void update_warp_drive(Spacecraft& ship);

    void generate_asteroids();
    void maintain_station_asteroid_fields();
    void replenish_asteroids(const OrbitalStation& station, StarSystem& system, std::mt19937& rng);
    void generate_asteroids_for_system(std::uint32_t system_id, const Vec2& anchor);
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
    void update_missiles(double time_step);
    void update_missile(Missile& missile, double time_step);

    // Рассчитывает направление и долю тяги системы наведения
    double guidance_throttle(Missile& missile, double time_step, const Vec2& missile_gravity);

    void update_projectiles(double time_step);
    void update_asteroids(double time_step);
    void update_docked_ships();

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
    double pan_angle_at(double time) const;
    Vec2 saturn_position_at(double time) const;
    Vec2 saturn_velocity_at(double time) const;
    Vec2 pan_position_at(double time) const;
    Vec2 pan_velocity_at(double time) const;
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
    Vec2 gravity_acceleration_at_time(const Vec2& position, double time, bool include_saturn, bool include_pan) const;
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

    std::uint32_t next_id();

    std::uint64_t session_generation_value{};
    std::uint32_t seed_value{42}; // Seed текущей симуляции
    bool replenish_station_fields{};
    std::map<std::uint32_t, std::mt19937> asteroid_streams;
    std::mt19937 random_generator; // Детерминированный генератор случайных чисел
    std::uint32_t next_entity_id{1};
    std::uint32_t active_spacecraft_id{0};
    std::uint32_t solar_system_id{0};
    std::uint32_t active_star_system_id{0};
    std::uint32_t saturn_body_id{0};
    std::uint32_t pan_body_id{0};
    std::uint64_t warp_request_sequence{};
    std::uint64_t warp_transit_sequence{};
    SimTick sim_tick{};
    long double tick_fraction{};
    EventScheduler scheduler;
    bool isolated_coasting{};
    std::uint64_t coast_work{};
    std::set<std::uint32_t> coast_owners;
    std::set<std::uint32_t> coast_pins;
    std::vector<std::uint32_t> coast_wakeups;
    void update_isolated_coast_owners(double time_step);
    bool step_isolated_coast(Spacecraft& ship, double time_step);
    std::vector<std::uint32_t> warp_work;
    std::map<std::uint32_t, std::size_t> spacecraft_indices;
    std::map<std::uint32_t, std::pair<Vec2, double>> civilian_acceleration;
    double simulation_time{0.0}; // с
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
    };

    // Храним позиции, а не указатели во вложенные векторы мира.
    static WorldLookup build_world_lookup(const Universe& universe);
    const StarSystem& system_at(SystemPosition position) const;
    Universe universe_state;
    WorldLookup world_lookup;
    OrbitalMotionSystem orbital_motion;
    RoutePlanner route_planner;
    std::vector<Spacecraft> spacecraft_list;
    std::vector<OrbitalStation> station_list;
    std::vector<Missile> missile_list;
    std::vector<Projectile> projectile_list;
    std::vector<Asteroid> asteroid_list;
    std::vector<GravitySource> gravity_sources;
    Telemetry ship_telemetry;
    std::vector<SimulationEvent> event_queue;
    double pan_angular_velocity{0.0}; // Угловая скорость двухтельной системы
};

} // namespace sim
