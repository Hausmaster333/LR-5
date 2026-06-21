#pragma once

#include "sim/Vec2.hpp"

#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace sim {

using EntityId = std::uint32_t;

bool sweptRelativeCircleHit(const Vec2& relativeStart, const Vec2& relativeEnd, double combinedRadius);

namespace constants {
constexpr double pi = 3.14159265358979323846;
constexpr double gravitationalConstant = 6.67430e-11;
constexpr double standardGravity = 9.80665;
constexpr double fixedTimeStep = 1.0 / 120.0;

constexpr double shipDryMass = 28'000.0;
constexpr double shipInitialFuel = 24'000.0;
constexpr int shipInitialStandardAmmo = 8;
constexpr int shipInitialHomingAmmo = 16;
constexpr double standardMissileWetMass = 250.0;
constexpr double homingMissileWetMass = 400.0;
constexpr double railgunProjectileMass = 40.0;
constexpr double targetAcquisitionRange = 6'000.0;
constexpr double missileSeekerRange = 10'000.0;
constexpr std::size_t targetAsteroidPopulation = 60;
constexpr std::size_t maximumAsteroidPopulation = 80;

constexpr double stationDryMass = 120'000'000.0;
constexpr double stationWidth = 1'400.0;
constexpr double stationHeight = 800.0;
constexpr double stationShieldRadius = 1'100.0;

constexpr double saturnMass = 5.6834e26;
constexpr double saturnMeanRadius = 58.232e6;
constexpr double panMass = 4.95e15;
constexpr double panMeanRadius = 14.1e3;
constexpr double panOrbitalRadius = 133.584e6;
constexpr double aRingInnerRadius = 122.170e6;
constexpr double aRingOuterRadius = 136.775e6;
} // namespace constants

enum class SpacecraftClass { Interceptor, HeavyCruiser };
enum class WeaponType { StandardMissile, HomingMissile, Railgun };
enum class MissileType { Standard, Homing };
enum class AsteroidMotion { Static, Inertial, Gravitating };
enum class GuidanceState { None, Tracking, Lost, Ballistic };
enum class TargetSelectionStatus { Acquired, Empty, OutOfRange };
enum class EngineRole { Main, Left, Right };
enum class DockClass { Small, Medium, Heavy };
enum class DockingState { Free, Docked };
enum class SimulationEventType {
    ShieldImpact,
    StationImpact,
    AsteroidDestroyed,
    SpacecraftDestroyed
};

struct FireResult {
    bool success{false};
    std::optional<EntityId> missileId;
    std::optional<EntityId> projectileId;
    std::string error;
};

struct TargetSelectionResult {
    TargetSelectionStatus status{TargetSelectionStatus::Empty};
    std::optional<EntityId> targetId;
    double distance{0.0};
};

struct DockingResult {
    bool success{false};
    bool docked{false};
    std::string error;
    bool assisting{false};
};

struct SimulationEvent {
    SimulationEventType type{SimulationEventType::ShieldImpact};
    Vec2 position{};
    Vec2 velocity{};
    EntityId entityId{0};
    double magnitude{1.0};
};

struct ControlState {
    bool centralEngine{false};
    bool leftEngine{false};
    bool rightEngine{false};
    bool retroEngine{false};
    bool gimbalLeft{false};
    bool gimbalRight{false};
};

struct RigidBody2D {
    Vec2 position{};
    Vec2 velocity{};
    double angle{0.0};
    double angularVelocity{0.0};
    double mass{1.0};
    double inertia{1.0};
    Vec2 accumulatedForce{};
    double accumulatedTorque{0.0};

    void clearAccumulators();
    void applyForce(const Vec2& force);
    void applyForceAtPoint(const Vec2& force, const Vec2& worldPoint);
    void integrate(double dt);
};

struct Engine {
    std::string name;
    EngineRole role{EngineRole::Main};
    Vec2 localPosition{};
    double maximumThrust{0.0};
    double specificImpulse{0.0};
    double gimbalAngle{0.0};
    double maximumGimbal{0.0};
    bool active{false};
    double actualThrust{0.0};
    bool reverseCapable{true};
    bool reversing{false};
    double reverseThrustFactor{0.30};

    double massFlowAtFullThrust() const;
};

struct GunTurret {
    Vec2 localPosition{};
    double localAngle{0.0};
    double desiredLocalAngle{0.0};
    double maximumTurnRate{constants::pi / 2.0};
    double aimError{0.0};
    double muzzleFlashTimer{0.0};
};

struct Spacecraft {
    EntityId id{0};
    SpacecraftClass spacecraftClass{SpacecraftClass::Interceptor};
    std::string name;
    RigidBody2D body;
    Vec2 previousPosition{};
    double length{30.0};
    double width{18.0};
    double dryMass{constants::shipDryMass};
    double fuelMass{constants::shipInitialFuel};
    double maximumFuelMass{constants::shipInitialFuel};
    int standardAmmo{constants::shipInitialStandardAmmo};
    int maximumStandardAmmo{constants::shipInitialStandardAmmo};
    int homingAmmo{constants::shipInitialHomingAmmo};
    int maximumHomingAmmo{constants::shipInitialHomingAmmo};
    int railgunAmmo{0};
    int maximumRailgunAmmo{0};
    double hitPoints{100.0};
    double maximumHitPoints{100.0};
    double collisionRadius{12.0};
    double hatchTimer{0.0};
    double weaponCooldown{0.0};
    int nextMissileHatch{0};
    int nextTurret{0};
    std::vector<Engine> engines;
    std::vector<GunTurret> turrets;
    WeaponType selectedWeapon{WeaponType::StandardMissile};
    std::optional<EntityId> selectedTarget;
    DockingState dockingState{DockingState::Free};
    std::optional<std::size_t> dockedPort;
    std::optional<std::size_t> dockingAssistPort;
    double standardSupplyProgress{0.0};
    double homingSupplyProgress{0.0};
    double shellSupplyProgress{0.0};

    double totalMass() const;
    double momentOfInertia() const;
    Vec2 sternPoint() const;
    bool alive() const { return hitPoints > 0.0; }
    bool docked() const { return dockingState == DockingState::Docked; }
    bool supportsWeapon(WeaponType type) const;
};

struct Missile {
    EntityId id{0};
    EntityId ownerShipId{0};
    MissileType type{MissileType::Standard};
    RigidBody2D body;
    Vec2 previousPosition{};
    double dryMass{0.0};
    double fuelMass{0.0};
    double maximumThrust{0.0};
    double specificImpulse{0.0};
    double age{0.0};
    double travelledDistance{0.0};
    double collisionRadius{2.0};
    double seekerRange{constants::missileSeekerRange};
    double actualThrust{0.0};
    bool armed{false};
    bool alive{true};
    std::optional<EntityId> target;
    GuidanceState guidanceState{GuidanceState::None};

    double totalMass() const { return dryMass + fuelMass; }
    double massFlowAtFullThrust() const;
    bool canTrack(const Vec2& targetPosition) const {
        return (targetPosition - body.position).length() <= seekerRange;
    }
};

struct Projectile {
    EntityId id{0};
    EntityId ownerShipId{0};
    RigidBody2D body;
    Vec2 previousPosition{};
    double radius{1.0};
    double age{0.0};
    bool alive{true};
};

struct Asteroid {
    EntityId id{0};
    AsteroidMotion motion{AsteroidMotion::Static};
    RigidBody2D body;
    Vec2 previousPosition{};
    double radius{10.0};
    double lastShipHitTime{-1000.0};
    std::uint32_t geometrySeed{0};
    bool alive{true};
    bool shieldAffected{false};
    Vec2 shieldForce{};
};

struct GravitySource {
    std::string name;
    Vec2 position{};
    double mass{0.0};
    double radius{0.0};
    bool enabled{true};
};

struct StationCollider {
    Vec2 localCenter{};
    double radius{0.0};
};

struct DockingPort {
    std::size_t id{0};
    std::string name;
    DockClass dockClass{DockClass::Small};
    Vec2 localPosition{};
    Vec2 outwardNormal{1.0, 0.0};
    double maximumShipLength{80.0};
    std::optional<EntityId> occupiedShip;
};

struct OrbitalStation {
    EntityId id{0};
    RigidBody2D body;
    Vec2 previousPosition{};
    double dryMass{constants::stationDryMass};
    double width{constants::stationWidth};
    double height{constants::stationHeight};
    double shieldRadius{constants::stationShieldRadius};
    Vec2 desiredPosition{};
    Vec2 desiredVelocity{};
    double desiredAngle{0.0};
    std::vector<StationCollider> colliders;
    std::vector<DockingPort> ports;

    Vec2 worldPoint(const Vec2& localPoint) const;
    Vec2 worldDirection(const Vec2& localDirection) const;
    double compositeMass(const std::vector<Spacecraft>& ships) const;
    double compositeInertia(const std::vector<Spacecraft>& ships) const;
};

struct DockingSolution {
    bool hasPort{false};
    std::size_t portId{0};
    DockClass dockClass{DockClass::Small};
    double distance{0.0};
    double relativeSpeed{0.0};
    double orientationError{0.0};
    bool compatible{false};
    bool available{false};
    bool canDock{false};
};

struct Telemetry {
    Vec2 netForce{};
    Vec2 acceleration{};
    Vec2 saturnAcceleration{};
    Vec2 panAcceleration{};
    double netTorque{0.0};
    double angularAcceleration{0.0};
    double centralThrust{0.0};
    double leftThrust{0.0};
    double rightThrust{0.0};
    double retroThrust{0.0};
};

struct StationTelemetry {
    Vec2 stationkeepingForce{};
    double stationkeepingTorque{0.0};
    Vec2 shieldReactionForce{};
    int shieldContacts{0};
};

class Simulation {
public:
    explicit Simulation(std::uint32_t seed = 42);

    void reset(std::uint32_t seed);
    void step(double dt, const ControlState& controls);
    FireResult tryFire(MissileType type);
    FireResult tryFire(WeaponType type);
    DockingResult tryToggleDocking();
    TargetSelectionResult selectTarget(const Vec2& worldPosition, double radius);
    TargetSelectionResult selectTarget(EntityId targetId);
    void maintainAsteroidField(Vec2 cameraPosition, double visibleWorldRadius);
    void clearTarget();
    void togglePanGravity();
    void cycleActiveSpacecraft();

    Vec2 gravityAccelerationAt(const Vec2& position, bool includeSaturn = true,
                               bool includePan = true) const;

    const Spacecraft& spacecraft() const { return activeSpacecraft(); }
    const std::vector<Spacecraft>& spacecrafts() const { return spacecrafts_; }
    const Spacecraft& activeSpacecraft() const;
    Spacecraft& activeSpacecraft();
    const Spacecraft* findSpacecraft(EntityId id) const;
    Spacecraft* findSpacecraft(EntityId id);
    EntityId activeSpacecraftId() const { return activeSpacecraftId_; }
    const OrbitalStation& station() const { return station_; }
    OrbitalStation& station() { return station_; }
    const std::vector<Missile>& missiles() const { return missiles_; }
    const std::vector<Projectile>& projectiles() const { return projectiles_; }
    const std::vector<Asteroid>& asteroids() const { return asteroids_; }
    std::vector<Asteroid>& asteroids() { return asteroids_; }
    const std::vector<GravitySource>& gravitySources() const { return gravitySources_; }
    const Telemetry& telemetry() const { return telemetry_; }
    const StationTelemetry& stationTelemetry() const { return stationTelemetry_; }
    std::vector<SimulationEvent> consumeEvents();
    DockingSolution dockingSolution() const;
    std::optional<EntityId> selectedTarget() const { return activeSpacecraft().selectedTarget; }
    WeaponType selectedWeapon() const { return activeSpacecraft().selectedWeapon; }
    void setSelectedWeapon(WeaponType type);
    void setSelectedWeapon(MissileType type);
    std::uint32_t seed() const { return seed_; }
    int score() const { return score_; }
    double time() const { return simulationTime_; }
    double referenceFrameSpeed() const { return referenceFrameVelocity_.length(); }
    bool panGravityEnabled() const;
    const Missile* findMissile(EntityId id) const;
    double selectedTargetDistance() const;
    bool selectedTargetInRange() const;

private:
    void initializeReferenceFrame();
    void initializeSpacecrafts();
    void initializeStation();
    void updateGravitySources();
    void generateAsteroids();
    void spawnAsteroid(AsteroidMotion motion, const Vec2& anchor,
                       double minimumDistance, double maximumDistance);
    void updateSpacecrafts(double dt, const ControlState& controls);
    void updateTurrets(double dt, Spacecraft& ship);
    void updateMissiles(double dt);
    void updateProjectiles(double dt);
    void updateAsteroids(double dt);
    void updateStation(double dt);
    void updateDockedShips(double dt);
    void resolveCollisions();
    void resolveStationCollisions();
    void removeDeadEntities();
    FireResult fireMissile(Spacecraft& ship, MissileType type);
    FireResult fireRailgun(Spacecraft& ship);
    bool targetExists(EntityId id) const;
    bool asteroidIsProtected(EntityId id) const;
    const Asteroid* findAsteroid(EntityId id) const;
    Asteroid* findAsteroid(EntityId id);
    DockClass requiredDockClass(const Spacecraft& ship) const;
    void latchSpacecraft(Spacecraft& ship, std::size_t portId);
    void damageSpacecraft(Spacecraft& ship, double damage, const Vec2& impactPosition);
    void pushEvent(SimulationEventType type, const Vec2& position,
                   const Vec2& velocity, EntityId entityId, double magnitude);
    EntityId nextId();

    std::uint32_t seed_{42};
    std::mt19937 random_;
    EntityId nextEntityId_{1};
    EntityId activeSpacecraftId_{0};
    double simulationTime_{0.0};
    int score_{0};
    std::vector<Spacecraft> spacecrafts_;
    OrbitalStation station_;
    std::vector<Missile> missiles_;
    std::vector<Projectile> projectiles_;
    std::vector<Asteroid> asteroids_;
    std::vector<GravitySource> gravitySources_;
    Telemetry telemetry_;
    StationTelemetry stationTelemetry_;
    std::vector<SimulationEvent> events_;

    Vec2 initialShipWorldPosition_{};
    Vec2 initialStationWorldPosition_{};
    Vec2 referenceFrameVelocity_{};
    double panAngularVelocity_{0.0};
    double stationAngularVelocity_{0.0};
    double lastAsteroidMaintenanceTime_{-1000.0};
};

} // namespace sim
