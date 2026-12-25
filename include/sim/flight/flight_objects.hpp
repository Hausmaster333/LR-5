#pragma once

#include "sim/flight/equipment.hpp"
#include "sim/flight/station.hpp"
#include "sim/models/assembly.hpp"

namespace sim {

struct WarpDriveSettings {
    using StableStorage = void;
    using SnapshotStorage = void;

    double opening_duration;
    double exit_duration;
    double cooldown_duration;
    double nominal_preparation{};
    double nominal_transit{};
    double storm_protection{};
};

struct WarpExecution {
    using StableStorage = void;
    using SnapshotStorage = void;

    WarpState state;
    WarpIssue issue;
    bool automatic_replan;
    double state_timer;
    travel::Tick phase_ticks;
    travel::Tick transit_ticks;
    travel::Tick admitted_tick;
    double preparation_duration;
    double transit_duration;
    Route route;
    std::size_t current_route_index;
    travel::Tick delay_ticks{};
    Vec2 exit_offset{};
    double entry_storm{};
};

template <bool ReadOnly>
struct WarpView {
    ObjectField<ReadOnly, WarpExecution>* state;
    const WarpExecution& execution;
    WarpExecution& write() requires (!ReadOnly) {
        if (!state) throw std::logic_error("world: missing warp drive");
        return *state;
    }
    const Location& location;
    const WarpDriveSettings& settings;

    std::uint64_t transit_id() const noexcept;
    void operator=(WarpDrive value) requires (!ReadOnly);
    WarpDrive idle_with_settings() const;
    double elapsed_seconds(travel::Tick now) const noexcept;
    double transit_progress_at(travel::Tick now) const noexcept;
    bool active() const { return execution.state != WarpState::Idle; }
};

struct Hull {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::string name;
    double length;
    double width;
    double bounding_radius;
};

struct CollisionShape {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::vector<CircleCollider> colliders;
};

struct Health {
    using StableStorage = void;
    using SnapshotStorage = void;

    double hit_points;
    double maximum_hit_points;
    double impact_energy_per_hit_point;
};

struct FuelTank {
    using StableStorage = void;
    using SnapshotStorage = void;

    double fuel_mass;
    double maximum_fuel_mass;
};

struct EnergyStorage {
    using StableStorage = void;
    using SnapshotStorage = void;

    double warp_energy_j;
};

struct CargoHold {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::uint64_t cargo_capacity_lots;
    std::uint64_t cargo_lots{};
    double mass_per_lot{};
};

struct CargoManifest {
    using SnapshotStorage = void;
    std::optional<std::uint64_t> cargo_order;
    std::optional<std::uint32_t> cargo_task;
};

struct Ammunition {
    using StableStorage = void;
    using SnapshotStorage = void;

    int standard_ammo;
    int homing_ammo;
    int railgun_ammo;
};

struct WeaponLoadout {
    using StableStorage = void;
    using SnapshotStorage = void;

    MissileSpecification standard_missile;
    MissileSpecification homing_missile;
    RailgunSpecification railgun;
    std::optional<PrototypeId> standard_series;
    std::optional<PrototypeId> homing_series;
    std::optional<PrototypeId> railgun_series;

    bool supports(WeaponType type, bool has_turrets) const {
        switch (type) {
            case WeaponType::StandardMissile: return standard_series.has_value();
            case WeaponType::HomingMissile: return homing_series.has_value();
            case WeaponType::Railgun: return has_turrets && railgun_series.has_value();
        }
        return false;
    }
};

struct WeaponsControl {
    using StableStorage = void;
    using SnapshotStorage = void;

    double weapon_cooldown;
    int next_missile_hatch;
    std::size_t next_turret;
    WeaponType selected_weapon;
};

struct MissileLauncher {
    using StableStorage = void;
    using SnapshotStorage = void;

    LauncherDefinition definition;
    double remaining{};
};

struct Sensors {
    using StableStorage = void;
    using SnapshotStorage = void;

    double radar_range;
    double target_acquisition_range;
    bool enabled{true};
    double survey_range{};
};

// Пределы для кругового обзора. Источники и их состояние остаются на своих Entity.
struct SensorCoverage {
    using StableStorage = void;
    using SnapshotStorage = void;

    double radar_range{};
    double target_acquisition_range{};
    double survey_range{};
};

void refresh_sensors(WorldRegistry& world, ecs::Entity root);
void instantiate(WorldRegistry& world, ecs::Entity module, const LauncherDefinition& definition);

struct TargetLock {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::optional<std::uint32_t> selected_target;
};

struct BallisticMotion {
    using SnapshotStorage = void;
};

struct FlightControlDefinition {};

struct FlightControl {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::optional<DockingReference> docking_assist;
};

template <bool ReadOnly>
class AssemblyAccess {
    private:
        WorldRegistry::Access<ReadOnly>& owner;
        ecs::Entity entity;

    public:
        AssemblyAccess(WorldRegistry::Access<ReadOnly>& world, ecs::Entity root) : owner(world), entity(root) {}
        void refresh() requires (!ReadOnly) { refresh_assembly(owner, entity); }
        void set_fuel(double quantity) requires (!ReadOnly) { set_assembly_fuel(owner, entity, quantity); }
};

struct Maneuver {
    std::uint32_t id;
    SystemAddress<false> current_system_id;
    BodyView<false> body;
    Vec2& previous_position;
    const Health& health;
    const Hull& hull;
    const AssemblyMass& assembly_mass;
    const double& fuel_mass;
    AssemblyAccess<false> assembly;
    WarpState warp_state;
    std::optional<DockingReference>& docking_assist;
    ModulesView<Engine, EngineView, false> engines;
    bool& engine_work;
    Vec2& assisted_throttle;

    Vec2 world_point(Vec2 local) const { return body.position + rotated(local - assembly_mass.center, body.angle); }
};

// Заимствуется только на время наведения или выстрела.
struct WeaponPlatform {
    std::uint32_t id;
    SystemAddress<false> current_system_id;
    BodyView<false> body;
    Vec2& previous_position;
    const AssemblyMass& mass;
    AssemblyAccess<false> assembly;
    const WeaponLoadout& weapon_models;
    Ammunition& ammo;
    WeaponsControl& controls;
    const std::optional<std::uint32_t>& selected_target;
    double target_acquisition_range;
    ModulesView<GunTurret, GunTurretView, false> turrets;

    Vec2 world_point(Vec2 local) const { return body.position + rotated(local - mass.center, body.angle); }
};

std::optional<WeaponPlatform> weapon_platform(WorldRegistry& world, ecs::Entity root);

template <bool ReadOnly>
struct FlightState {
    const std::uint32_t& id;
    SystemAddress<ReadOnly> current_system_id;
    BodyView<ReadOnly> body;
    ObjectField<ReadOnly, Vec2>& previous_position;
    ObjectField<ReadOnly, double>& previous_angle;
    ObjectField<ReadOnly, double>& length;
    ObjectField<ReadOnly, double>& bounding_radius;
    ObjectField<ReadOnly, std::vector<CircleCollider>>& colliders;
    ObjectField<ReadOnly, double>& hit_points;
    ObjectField<ReadOnly, double>& maximum_hit_points;
    ObjectField<ReadOnly, double>& impact_energy_per_hit_point;
    const double& fuel_mass;
    const double& maximum_fuel_mass;
    const double& warp_energy_j;
    const std::optional<std::uint32_t>& selected_target;
    ObjectField<ReadOnly, std::optional<DockingReference>>& docking_assist;
    DockingAddress<ReadOnly> docking;
    WarpView<ReadOnly> warp_drive;
    ObjectField<ReadOnly, Location>& location;
    const AssemblyMass& assembly_mass;
    AssemblyAccess<ReadOnly> assembly;
    ObjectField<ReadOnly, EnergyStorage>* energy;
    const Health* drive_health;

    bool warp_available() const noexcept {
        return energy && (!drive_health || drive_health->hit_points > 0);
    }

    double total_mass() const;
    double moment_of_inertia() const;
    void update_mass_properties() requires (!ReadOnly);
    void set_fuel(double quantity) requires (!ReadOnly);
    void set_warp_energy(double quantity) requires (!ReadOnly) {
        if (!energy) throw std::invalid_argument("world: no warp energy storage");
        energy->warp_energy_j = quantity;
    }
    void enter_transit(std::uint64_t transit_id) requires (!ReadOnly);
    Vec2 structural_origin() const { return body.position - rotated(assembly_mass.center, body.angle); }
    Vec2 world_point(Vec2 local) const { return body.position + rotated(local - assembly_mass.center, body.angle); }
    Vec2 previous_world_point(Vec2 local) const {
        return previous_position + rotated(local - assembly_mass.center, previous_angle);
    }
    Vec2 stern_point() const { return world_point({-length * 0.5, 0.0}); }
    bool alive() const { return hit_points > 0.0; }
    bool physically_present() const noexcept { return alive() && !std::holds_alternative<InTransit>(location.value); }
    bool physically_present_in(std::uint32_t system_id) const noexcept {
        return physically_present() && current_system_id == system_id;
    }
    bool docked() const { return docking.has_value(); }
};

using FlightRead = FlightState<true>;
struct FlightWrite : FlightState<false> {
    const FlightRead& read;
};

FlightWrite flight_state(WorldRegistry& world, ecs::Entity root, const FlightRead& read);

template <bool ReadOnly>
struct SpacecraftView : FlightState<ReadOnly> {
    ObjectField<ReadOnly, std::string>& name;
    ObjectField<ReadOnly, double>& width;
    const double& dry_mass;
    const std::uint64_t& cargo_capacity_lots;
    const std::uint64_t& cargo_lots;
    const int& standard_ammo;
    const int& homing_ammo;
    const int& railgun_ammo;
    const MissileSpecification& standard_missile;
    const MissileSpecification& homing_missile;
    const RailgunSpecification& railgun;
    const double& weapon_cooldown;
    const int& next_missile_hatch;
    const std::size_t& next_turret;
    const WeaponType& selected_weapon;
    const double& radar_range;
    const double& target_acquisition_range;
    ModulesView<Engine, EngineView, ReadOnly> engines;
    ModulesView<GunTurret, GunTurretView, ReadOnly> turrets;
    const WeaponLoadout& weapon_models;
    ObjectField<ReadOnly, bool>& engine_work;
    const Vec2& assisted_throttle;
    ObjectField<ReadOnly, WeaponsControl>* weapons_control;

    bool supports_weapon(WeaponType type) const { return weapon_models.supports(type, !turrets.empty()); }

    const SpacecraftView<true>* read_projection{};
    operator const SpacecraftView<true>&() const requires (!ReadOnly) { return *read_projection; }
};

using SpacecraftRead = SpacecraftView<true>;
using SpacecraftWrite = SpacecraftView<false>;

template <>
template <>
SpacecraftWrite ObjectCollection<FlightControl, SpacecraftView>::project<false>(WorldRegistry&, ecs::Entity);
template <>
template <>
SpacecraftRead ObjectCollection<FlightControl, SpacecraftView>::project<true>(const WorldRegistry&, ecs::Entity);

struct OrbitControlDefinition {
    double shield_radius{};
    double maximum_acceleration{0.005};
    double maximum_angular_acceleration{5e-6};
    double specific_impulse{3000};
};

// Дистанционный грузовой интерфейс нужен на обоих концах соединения.
struct MiningRig {
    using SnapshotStorage = void;
    double lots_per_second{};
    double reach_m{};
};

void instantiate(WorldRegistry& world, ecs::Entity module, const MiningRig& rig);
const MiningRig* mining_rig(const WorldRegistry& world, std::uint32_t actor);

struct CargoTerminal {
    using SnapshotStorage = void;
    double range_m{};
};

void instantiate(WorldRegistry& world, ecs::Entity root, const CargoTerminal& terminal);

struct DockingPorts {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::vector<DockingPort> ports;
    MassMoments docked_mass{};
    double shield_radius{};
};

struct StationOrbit {
    using StableStorage = void;
    using SnapshotStorage = void;

    ecs::Entity parent;
    Orbit target_orbit;
    bool stationkeeping_enabled;
    StationTelemetry telemetry;
};

class OrbitalParentId {
    private:
        const WorldRegistry& owner;
        const ecs::Entity& parent;

    public:
        OrbitalParentId(const WorldRegistry& world, const ecs::Entity& entity)
            : owner(world), parent(entity) {}
        operator std::uint32_t() const noexcept { return owner.identity_of(parent); }
};

template <bool ReadOnly>
struct DockingHostView {
    const std::uint32_t& id;
    SystemAddress<ReadOnly> current_system_id;
    BodyView<ReadOnly> body;
    ObjectField<ReadOnly, Vec2>& previous_position;
    ObjectField<ReadOnly, double>& previous_angle;
    ObjectField<ReadOnly, Vec2>& center_of_mass_offset;
    ObjectField<ReadOnly, double>& shield_radius;
    ObjectField<ReadOnly, std::vector<DockingPort>>& ports;
    const AssemblyMass& assembly_mass;
    const Health* health;

    bool operational() const { return !health || health->hit_points > 0; }
    Vec2 structural_origin() const { return body.position - rotated(center_of_mass_offset, body.angle); }
    Vec2 world_point(const Vec2& local_point) const { return structural_origin() + rotated(local_point, body.angle); }
    Vec2 world_direction(const Vec2& local_direction) const { return rotated(local_direction, body.angle).normalized(); }

};

using DockingHostRead = DockingHostView<true>;
using DockingHostWrite = DockingHostView<false>;

template <>
template <>
DockingHostWrite ObjectCollection<DockingPorts, DockingHostView>::project<false>(WorldRegistry&, ecs::Entity);
template <>
template <>
DockingHostRead ObjectCollection<DockingPorts, DockingHostView>::project<true>(const WorldRegistry&, ecs::Entity);

template <bool ReadOnly>
struct OrbitalStationView : DockingHostView<ReadOnly> {
    ObjectField<ReadOnly, std::string>& name;
    const double& dry_mass;
    ObjectField<ReadOnly, double>& width;
    ObjectField<ReadOnly, double>& height;
    ObjectField<ReadOnly, std::vector<StationCollider>>& colliders;
    OrbitalParentId orbit_parent_body_id;
    ObjectField<ReadOnly, Orbit>& target_orbit;
    ObjectField<ReadOnly, bool>& stationkeeping_enabled;
    ObjectField<ReadOnly, StationTelemetry>& telemetry;
    const double& stationkeeping_fuel_mass;
    AssemblyAccess<ReadOnly> assembly;
    double base_mass() const { return dry_mass + stationkeeping_fuel_mass; }

    const OrbitalStationView<true>* read_projection{};
    operator const OrbitalStationView<true>&() const requires (!ReadOnly) { return *read_projection; }
};

struct WarpDefinition {
    WarpDriveSettings settings;
    EnergyStorage energy;
};

struct ArmamentDefinition {
    Ammunition ammunition;
    WeaponLoadout weapons;
    WeaponsControl controls;
};

void instantiate(WorldRegistry& world, ecs::Entity root, const DockingPorts& ports);
void instantiate(WorldRegistry& world, ecs::Entity root, const CollisionShape& shape);
void instantiate(WorldRegistry& world, ecs::Entity root, const Hull& hull);


void instantiate(WorldRegistry& world, ecs::Entity root, const ArmamentDefinition& model);
void instantiate(WorldRegistry& world, ecs::Entity root, const WarpDefinition& model);
void instantiate(WorldRegistry& world, ecs::Entity root, const Sensors& model);
void instantiate(WorldRegistry& world, ecs::Entity root, const OrbitControlDefinition& control);
void instantiate(WorldRegistry& world, ecs::Entity root, const FlightControlDefinition&);
using OrbitalStationRead = OrbitalStationView<true>;
using OrbitalStationWrite = OrbitalStationView<false>;

template <>
template <>
OrbitalStationWrite ObjectCollection<StationOrbit, OrbitalStationView>::project<false>(WorldRegistry&, ecs::Entity);
template <>
template <>
OrbitalStationRead ObjectCollection<StationOrbit, OrbitalStationView>::project<true>(const WorldRegistry&, ecs::Entity);

} // namespace sim

#include "sim/flight/flight_objects.tpp"
