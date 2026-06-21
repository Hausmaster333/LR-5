#pragma once

#include "sim/Vec2.hpp"

#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace sim {

using EntityId = std::uint32_t;

bool sweptRelativeCircleHit(const Vec2& relativeStart, const Vec2& relativeEnd,
                            double combinedRadius);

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
constexpr double targetAcquisitionRange = 6'000.0;
constexpr double missileSeekerRange = 10'000.0;
constexpr std::size_t targetAsteroidPopulation = 60;
constexpr std::size_t maximumAsteroidPopulation = 80;

constexpr double saturnMass = 5.6834e26;
constexpr double saturnMeanRadius = 58.232e6;
constexpr double panMass = 4.95e15;
constexpr double panMeanRadius = 14.1e3;
constexpr double panOrbitalRadius = 133.584e6;
constexpr double aRingInnerRadius = 122.170e6;
constexpr double aRingOuterRadius = 136.775e6;
} // namespace constants

enum class MissileType { Standard, Homing };
enum class AsteroidMotion { Static, Inertial, Gravitating };
enum class GuidanceState { None, Tracking, Lost, Ballistic };
enum class TargetSelectionStatus { Acquired, Empty, OutOfRange };

struct FireResult {
    bool success{false};
    std::optional<EntityId> missileId;
    std::string error;
};

struct TargetSelectionResult {
    TargetSelectionStatus status{TargetSelectionStatus::Empty};
    std::optional<EntityId> targetId;
    double distance{0.0};
};

struct ControlState {
    bool centralEngine{false};
    bool leftEngine{false};
    bool rightEngine{false};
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
    Vec2 localPosition{};
    double maximumThrust{0.0};
    double specificImpulse{0.0};
    double gimbalAngle{0.0};
    double maximumGimbal{0.0};
    bool active{false};
    double actualThrust{0.0};

    double massFlowAtFullThrust() const;
};

struct Spacecraft {
    RigidBody2D body;
    double dryMass{constants::shipDryMass};
    double fuelMass{constants::shipInitialFuel};
    int standardAmmo{constants::shipInitialStandardAmmo};
    int homingAmmo{constants::shipInitialHomingAmmo};
    double hitPoints{100.0};
    double collisionRadius{12.0};
    double hatchTimer{0.0};
    double weaponCooldown{0.0};
    Engine centralEngine;
    Engine leftEngine;
    Engine rightEngine;

    double totalMass() const;
    double momentOfInertia() const;
    bool alive() const { return hitPoints > 0.0; }
};

struct Missile {
    EntityId id{0};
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

struct Asteroid {
    EntityId id{0};
    AsteroidMotion motion{AsteroidMotion::Static};
    RigidBody2D body;
    Vec2 previousPosition{};
    double radius{10.0};
    double lastShipHitTime{-1000.0};
    std::uint32_t geometrySeed{0};
    bool alive{true};
};

struct GravitySource {
    std::string name;
    Vec2 position{};
    double mass{0.0};
    double radius{0.0};
    bool enabled{true};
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
};

class Simulation {
public:
    explicit Simulation(std::uint32_t seed = 42);

    void reset(std::uint32_t seed);
    void step(double dt, const ControlState& controls);
    FireResult tryFire(MissileType type);
    TargetSelectionResult selectTarget(const Vec2& worldPosition, double radius);
    TargetSelectionResult selectTarget(EntityId targetId);
    void maintainAsteroidField(const Vec2& cameraPosition, double visibleWorldRadius);
    void clearTarget();
    void togglePanGravity();

    Vec2 gravityAccelerationAt(const Vec2& position, bool includeSaturn = true,
                               bool includePan = true) const;

    const Spacecraft& spacecraft() const { return spacecraft_; }
    const std::vector<Missile>& missiles() const { return missiles_; }
    const std::vector<Asteroid>& asteroids() const { return asteroids_; }
    const std::vector<GravitySource>& gravitySources() const { return gravitySources_; }
    const Telemetry& telemetry() const { return telemetry_; }
    std::optional<EntityId> selectedTarget() const { return selectedTarget_; }
    MissileType selectedWeapon() const { return selectedWeapon_; }
    void setSelectedWeapon(MissileType type) { selectedWeapon_ = type; }
    std::uint32_t seed() const { return seed_; }
    int score() const { return score_; }
    double time() const { return simulationTime_; }
    double referenceFrameSpeed() const { return referenceFrameVelocity_.length(); }
    bool panGravityEnabled() const;
    const Missile* findMissile(EntityId id) const;
    double selectedTargetDistance() const;
    bool selectedTargetInRange() const;

private:
    void initializeSpacecraft();
    void initializeReferenceFrame();
    void updateGravitySources();
    void generateAsteroids();
    void spawnAsteroid(AsteroidMotion motion, const Vec2& anchor,
                       double minimumDistance, double maximumDistance);
    void updateSpacecraft(double dt, const ControlState& controls);
    void updateMissiles(double dt);
    void updateAsteroids(double dt);
    void resolveCollisions();
    void removeDeadEntities();
    bool targetExists(EntityId id) const;
    bool asteroidIsProtected(EntityId id) const;
    const Asteroid* findAsteroid(EntityId id) const;
    Asteroid* findAsteroid(EntityId id);
    EntityId nextId();

    std::uint32_t seed_{42};
    std::mt19937 random_;
    EntityId nextEntityId_{1};
    double simulationTime_{0.0};
    int score_{0};
    Spacecraft spacecraft_;
    std::vector<Missile> missiles_;
    std::vector<Asteroid> asteroids_;
    std::vector<GravitySource> gravitySources_;
    Telemetry telemetry_;
    std::optional<EntityId> selectedTarget_;
    MissileType selectedWeapon_{MissileType::Standard};

    Vec2 initialShipWorldPosition_{};
    Vec2 referenceFrameVelocity_{};
    double panAngularVelocity_{0.0};
    double lastAsteroidMaintenanceTime_{-1000.0};
};

} // namespace sim
