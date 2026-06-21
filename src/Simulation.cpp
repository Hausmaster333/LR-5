#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sim {
namespace {

double approach(double value, double target, double maximumDelta) {
    if (value < target) return std::min(value + maximumDelta, target);
    if (value > target) return std::max(value - maximumDelta, target);
    return target;
}

double randomRange(std::mt19937& random, double minimum, double maximum) {
    return std::uniform_real_distribution<double>(minimum, maximum)(random);
}

double distanceToRelativeSegmentSquared(const Vec2& start, const Vec2& end) {
    const Vec2 segment = end - start;
    const double lengthSquared = segment.lengthSquared();
    if (lengthSquared <= 1e-12) return start.lengthSquared();
    const double parameter = clamp(-dot(start, segment) / lengthSquared, 0.0, 1.0);
    return (start + segment * parameter).lengthSquared();
}

} // namespace

bool sweptRelativeCircleHit(const Vec2& relativeStart, const Vec2& relativeEnd,
                            double combinedRadius) {
    return distanceToRelativeSegmentSquared(relativeStart, relativeEnd)
        <= combinedRadius * combinedRadius;
}

void RigidBody2D::clearAccumulators() {
    accumulatedForce = {};
    accumulatedTorque = 0.0;
}

void RigidBody2D::applyForce(const Vec2& force) {
    accumulatedForce += force;
}

void RigidBody2D::applyForceAtPoint(const Vec2& force, const Vec2& worldPoint) {
    accumulatedForce += force;
    accumulatedTorque += cross(worldPoint - position, force);
}

void RigidBody2D::integrate(double dt) {
    if (mass <= 0.0 || inertia <= 0.0) return;
    const Vec2 acceleration = accumulatedForce / mass;
    const double angularAcceleration = accumulatedTorque / inertia;
    velocity += acceleration * dt;
    position += velocity * dt;
    angularVelocity += angularAcceleration * dt;
    angle = normalizeAngle(angle + angularVelocity * dt);
}

double Engine::massFlowAtFullThrust() const {
    if (specificImpulse <= 0.0) return 0.0;
    return maximumThrust / (specificImpulse * constants::standardGravity);
}

double Spacecraft::totalMass() const {
    return dryMass + fuelMass
        + standardAmmo * constants::standardMissileWetMass
        + homingAmmo * constants::homingMissileWetMass;
}

double Spacecraft::momentOfInertia() const {
    constexpr double length = 30.0;
    constexpr double width = 18.0;
    constexpr double fuelTankRadius = 5.0;
    constexpr double ammunitionBayRadius = 3.0;
    const double ammunitionMass = standardAmmo * constants::standardMissileWetMass
        + homingAmmo * constants::homingMissileWetMass;
    const double hull = dryMass * (length * length + width * width) / 12.0;
    const double fuelTank = 0.5 * fuelMass * fuelTankRadius * fuelTankRadius;
    const double ammunitionBay = 0.5 * ammunitionMass
        * ammunitionBayRadius * ammunitionBayRadius;
    return hull + fuelTank + ammunitionBay;
}

double Missile::massFlowAtFullThrust() const {
    if (specificImpulse <= 0.0) return 0.0;
    return maximumThrust / (specificImpulse * constants::standardGravity);
}

Simulation::Simulation(std::uint32_t seed) {
    reset(seed);
}

void Simulation::reset(std::uint32_t seed) {
    seed_ = seed;
    random_.seed(seed_);
    nextEntityId_ = 1;
    simulationTime_ = 0.0;
    score_ = 0;
    missiles_.clear();
    asteroids_.clear();
    gravitySources_.clear();
    selectedTarget_.reset();
    selectedWeapon_ = MissileType::Standard;
    telemetry_ = {};
    lastAsteroidMaintenanceTime_ = -1000.0;

    initializeReferenceFrame();
    initializeSpacecraft();
    updateGravitySources();
    generateAsteroids();
}

void Simulation::initializeReferenceFrame() {
    const double mu = constants::gravitationalConstant * constants::saturnMass;
    panAngularVelocity_ = std::sqrt(mu / std::pow(constants::panOrbitalRadius, 3.0));

    // The ship starts 200 km ahead of Pan along the ring. The coordinate frame
    // translates with the ship's initial circular-orbit velocity.
    initialShipWorldPosition_ = {constants::panOrbitalRadius, 200'000.0};
    const double orbitalRadius = initialShipWorldPosition_.length();
    const double orbitalSpeed = std::sqrt(mu / orbitalRadius);
    referenceFrameVelocity_ = perpendicular(initialShipWorldPosition_).normalized() * orbitalSpeed;

    gravitySources_.push_back({"Saturn", {}, constants::saturnMass,
                               constants::saturnMeanRadius, true});
    gravitySources_.push_back({"Pan", {}, constants::panMass,
                               constants::panMeanRadius, true});
}

void Simulation::initializeSpacecraft() {
    spacecraft_ = {};
    spacecraft_.dryMass = constants::shipDryMass;
    spacecraft_.fuelMass = constants::shipInitialFuel;
    spacecraft_.standardAmmo = constants::shipInitialStandardAmmo;
    spacecraft_.homingAmmo = constants::shipInitialHomingAmmo;
    spacecraft_.hitPoints = 100.0;
    spacecraft_.collisionRadius = 12.0;

    spacecraft_.centralEngine = {"Central", {-13.0, 0.0}, 700'000.0, 450.0,
                                 0.0, 15.0 * constants::pi / 180.0, false, 0.0};
    spacecraft_.leftEngine = {"Left", {-12.8, 4.8}, 160'000.0, 450.0,
                              0.0, 0.0, false, 0.0};
    spacecraft_.rightEngine = {"Right", {-12.8, -4.8}, 160'000.0, 450.0,
                               0.0, 0.0, false, 0.0};

    spacecraft_.body.position = {};
    spacecraft_.body.velocity = {};
    spacecraft_.body.angle = 0.0;
    spacecraft_.body.angularVelocity = 0.0;
    spacecraft_.body.mass = spacecraft_.totalMass();
    spacecraft_.body.inertia = spacecraft_.momentOfInertia();
}

void Simulation::updateGravitySources() {
    const Vec2 frameOrigin = initialShipWorldPosition_ + referenceFrameVelocity_ * simulationTime_;
    gravitySources_[0].position = -frameOrigin;

    const double panAngle = panAngularVelocity_ * simulationTime_;
    const Vec2 panWorldPosition{
        constants::panOrbitalRadius * std::cos(panAngle),
        constants::panOrbitalRadius * std::sin(panAngle)
    };
    gravitySources_[1].position = panWorldPosition - frameOrigin;
}

void Simulation::generateAsteroids() {
    for (int i = 0; i < 20; ++i) {
        spawnAsteroid(AsteroidMotion::Static, spacecraft_.body.position, 280.0, 8'000.0);
        spawnAsteroid(AsteroidMotion::Inertial, spacecraft_.body.position, 280.0, 8'000.0);
        spawnAsteroid(AsteroidMotion::Gravitating, spacecraft_.body.position, 280.0, 8'000.0);
    }
}

void Simulation::spawnAsteroid(AsteroidMotion motion, const Vec2& anchor,
                               double minimumDistance, double maximumDistance) {
    Asteroid asteroid;
    asteroid.id = nextId();
    asteroid.motion = motion;
    asteroid.radius = randomRange(random_, 7.0, 22.0);
    asteroid.geometrySeed = random_();

    const double angle = randomRange(random_, 0.0, 2.0 * constants::pi);
    const double distance = randomRange(random_, minimumDistance, maximumDistance);
    asteroid.body.position = anchor + Vec2{std::cos(angle), std::sin(angle)} * distance;
    asteroid.previousPosition = asteroid.body.position;

    const double surfaceDensity = 50.0;
    asteroid.body.mass = surfaceDensity * constants::pi * asteroid.radius * asteroid.radius;
    asteroid.body.inertia = 0.5 * asteroid.body.mass * asteroid.radius * asteroid.radius;
    asteroid.body.angle = randomRange(random_, -constants::pi, constants::pi);
    asteroid.body.angularVelocity = randomRange(random_, -0.25, 0.25);

    if (motion != AsteroidMotion::Static) {
        const double velocityAngle = randomRange(random_, 0.0, 2.0 * constants::pi);
        const double speed = randomRange(random_, 8.0, 45.0);
        asteroid.body.velocity = Vec2{std::cos(velocityAngle), std::sin(velocityAngle)} * speed;
    }
    asteroids_.push_back(asteroid);
}

void Simulation::maintainAsteroidField(const Vec2& cameraPosition, double visibleWorldRadius) {
    if (visibleWorldRadius > 8'000.0) return;
    if (simulationTime_ - lastAsteroidMaintenanceTime_ < 0.5) return;
    lastAsteroidMaintenanceTime_ = simulationTime_;

    asteroids_.erase(std::remove_if(asteroids_.begin(), asteroids_.end(),
        [&](const Asteroid& asteroid) {
            return !asteroidIsProtected(asteroid.id)
                && (asteroid.body.position - cameraPosition).length() > 25'000.0;
        }), asteroids_.end());

    const std::size_t localCount = static_cast<std::size_t>(std::count_if(
        asteroids_.begin(), asteroids_.end(), [&](const Asteroid& asteroid) {
            return (asteroid.body.position - cameraPosition).length() <= 12'000.0;
        }));
    const std::size_t required = localCount < constants::targetAsteroidPopulation
        ? constants::targetAsteroidPopulation - localCount : 0;
    const std::size_t available = asteroids_.size() < constants::maximumAsteroidPopulation
        ? constants::maximumAsteroidPopulation - asteroids_.size() : 0;
    const std::size_t spawnCount = std::min<std::size_t>({4, required, available});
    const double minimumDistance = clamp(visibleWorldRadius + 250.0, 1'000.0, 8'000.0);
    const double maximumDistance = std::min(12'000.0, minimumDistance + 4'000.0);

    for (std::size_t i = 0; i < spawnCount; ++i) {
        const auto motion = static_cast<AsteroidMotion>(nextEntityId_ % 3);
        spawnAsteroid(motion, cameraPosition, minimumDistance, maximumDistance);
    }
}

void Simulation::step(double dt, const ControlState& controls) {
    if (dt <= 0.0) return;
    simulationTime_ += dt;
    updateGravitySources();
    updateSpacecraft(dt, controls);
    updateMissiles(dt);
    updateAsteroids(dt);
    resolveCollisions();
    removeDeadEntities();
}

void Simulation::updateSpacecraft(double dt, const ControlState& controls) {
    auto& ship = spacecraft_;
    ship.body.mass = ship.totalMass();
    ship.body.inertia = ship.momentOfInertia();
    ship.body.clearAccumulators();

    constexpr double gimbalSpeed = 45.0 * constants::pi / 180.0;
    constexpr double returnSpeed = 60.0 * constants::pi / 180.0;
    double targetGimbal = 0.0;
    if (controls.gimbalLeft != controls.gimbalRight) {
        targetGimbal = controls.gimbalLeft
            ? ship.centralEngine.maximumGimbal
            : -ship.centralEngine.maximumGimbal;
        ship.centralEngine.gimbalAngle = approach(ship.centralEngine.gimbalAngle,
                                                  targetGimbal, gimbalSpeed * dt);
    } else {
        ship.centralEngine.gimbalAngle = approach(ship.centralEngine.gimbalAngle,
                                                  0.0, returnSpeed * dt);
    }

    ship.centralEngine.active = controls.centralEngine && ship.alive();
    ship.leftEngine.active = controls.leftEngine && ship.alive();
    ship.rightEngine.active = controls.rightEngine && ship.alive();

    double requestedMassFlow = 0.0;
    for (const Engine* engine : {&ship.centralEngine, &ship.leftEngine, &ship.rightEngine}) {
        if (engine->active) requestedMassFlow += engine->massFlowAtFullThrust();
    }
    double thrustScale = 1.0;
    if (requestedMassFlow > 0.0) {
        thrustScale = std::min(1.0, ship.fuelMass / (requestedMassFlow * dt));
    }
    if (ship.fuelMass <= 0.0) thrustScale = 0.0;

    telemetry_.saturnAcceleration = gravityAccelerationAt(ship.body.position, true, false);
    telemetry_.panAcceleration = gravityAccelerationAt(ship.body.position, false, true);
    const Vec2 gravityAcceleration = telemetry_.saturnAcceleration + telemetry_.panAcceleration;
    ship.body.applyForce(gravityAcceleration * ship.body.mass);

    auto applyEngine = [&](Engine& engine, double localGimbal) {
        engine.actualThrust = engine.active ? engine.maximumThrust * thrustScale : 0.0;
        if (engine.actualThrust <= 0.0) return;
        const Vec2 direction = rotated({1.0, 0.0}, ship.body.angle + localGimbal);
        const Vec2 force = direction * engine.actualThrust;
        const Vec2 applicationPoint = ship.body.position
            + rotated(engine.localPosition, ship.body.angle);
        ship.body.applyForceAtPoint(force, applicationPoint);
    };

    applyEngine(ship.centralEngine, ship.centralEngine.gimbalAngle);
    applyEngine(ship.leftEngine, 0.0);
    applyEngine(ship.rightEngine, 0.0);

    const double consumedFuel = requestedMassFlow * thrustScale * dt;
    ship.fuelMass = std::max(0.0, ship.fuelMass - consumedFuel);

    telemetry_.netForce = ship.body.accumulatedForce;
    telemetry_.netTorque = ship.body.accumulatedTorque;
    telemetry_.acceleration = telemetry_.netForce / ship.body.mass;
    telemetry_.angularAcceleration = telemetry_.netTorque / ship.body.inertia;
    telemetry_.centralThrust = ship.centralEngine.actualThrust;
    telemetry_.leftThrust = ship.leftEngine.actualThrust;
    telemetry_.rightThrust = ship.rightEngine.actualThrust;

    ship.body.integrate(dt);
    ship.hatchTimer = std::max(0.0, ship.hatchTimer - dt);
    ship.weaponCooldown = std::max(0.0, ship.weaponCooldown - dt);
}

void Simulation::updateMissiles(double dt) {
    for (auto& missile : missiles_) {
        if (!missile.alive) continue;
        missile.age += dt;
        missile.previousPosition = missile.body.position;
        if (missile.age >= 30.0) {
            missile.alive = false;
            continue;
        }

        missile.body.mass = missile.totalMass();
        missile.body.inertia = std::max(1.0, 0.5 * missile.body.mass
            * missile.collisionRadius * missile.collisionRadius);
        missile.body.clearAccumulators();
        const Vec2 missileGravity = gravityAccelerationAt(missile.body.position);
        missile.body.applyForce(missileGravity * missile.body.mass);

        double commandedThrottle = missile.type == MissileType::Standard ? 1.0 : 0.0;
        if (missile.type == MissileType::Homing) {
            if (missile.fuelMass <= 0.0) {
                missile.target.reset();
                missile.guidanceState = GuidanceState::Ballistic;
            } else if (missile.guidanceState == GuidanceState::Tracking) {
                const Asteroid* target = missile.target ? findAsteroid(*missile.target) : nullptr;
                if (!target) {
                    missile.target.reset();
                    missile.guidanceState = GuidanceState::Lost;
                } else {
                    const Vec2 relativePosition = target->body.position - missile.body.position;
                    const double distance = relativePosition.length();
                    if (!missile.canTrack(target->body.position)) {
                        missile.target.reset();
                        missile.guidanceState = GuidanceState::Lost;
                    } else if (distance > 1e-6) {
                        const Vec2 relativeVelocity = target->body.velocity - missile.body.velocity;
                        const Vec2 lineOfSight = relativePosition / distance;
                        const double closingSpeed = std::max(0.0,
                            -dot(relativeVelocity, lineOfSight));
                        const double maximumAcceleration = missile.maximumThrust / missile.body.mass;
                        const double discriminant = closingSpeed * closingSpeed
                            + 2.0 * maximumAcceleration * distance;
                        double timeToGo = (-closingSpeed + std::sqrt(std::max(0.0, discriminant)))
                            / std::max(maximumAcceleration, 1e-9);
                        timeToGo = clamp(timeToGo, 0.15, 8.0);

                        const Vec2 interceptAcceleration = 2.0
                            * (relativePosition + relativeVelocity * timeToGo)
                            / (timeToGo * timeToGo);
                        const Vec2 targetAcceleration = target->motion == AsteroidMotion::Gravitating
                            ? gravityAccelerationAt(target->body.position) : Vec2{};
                        Vec2 engineAcceleration = targetAcceleration
                            + interceptAcceleration - missileGravity;
                        const double requestedAcceleration = engineAcceleration.length();
                        if (requestedAcceleration > maximumAcceleration) {
                            engineAcceleration *= maximumAcceleration / requestedAcceleration;
                        }

                        if (engineAcceleration.lengthSquared() > 1e-12) {
                            const double desiredAngle = std::atan2(engineAcceleration.y,
                                                                   engineAcceleration.x);
                            const double difference = normalizeAngle(desiredAngle
                                                                     - missile.body.angle);
                            const double maximumTurn = constants::pi * dt;
                            missile.body.angle = normalizeAngle(missile.body.angle
                                + clamp(difference, -maximumTurn, maximumTurn));
                            const double remainingError = normalizeAngle(desiredAngle
                                                                         - missile.body.angle);
                            const double alignment = std::max(0.0, std::cos(remainingError));
                            commandedThrottle = clamp(engineAcceleration.length()
                                / maximumAcceleration, 0.0, 1.0) * alignment;
                        }
                    }
                }
            }
        }

        double thrustScale = 0.0;
        const double massFlow = missile.massFlowAtFullThrust();
        if (missile.fuelMass > 0.0 && massFlow > 0.0 && commandedThrottle > 0.0) {
            thrustScale = std::min(commandedThrottle,
                missile.fuelMass / (massFlow * dt));
            missile.fuelMass = std::max(0.0, missile.fuelMass - massFlow * thrustScale * dt);
        }
        const Vec2 thrustDirection{std::cos(missile.body.angle), std::sin(missile.body.angle)};
        missile.actualThrust = missile.maximumThrust * thrustScale;
        missile.body.applyForce(thrustDirection * missile.actualThrust);

        missile.body.integrate(dt);
        missile.travelledDistance += (missile.body.position - missile.previousPosition).length();
        missile.armed = missile.travelledDistance > spacecraft_.collisionRadius + 3.0;
    }
}

void Simulation::updateAsteroids(double dt) {
    for (auto& asteroid : asteroids_) {
        asteroid.previousPosition = asteroid.body.position;
        if (!asteroid.alive || asteroid.motion == AsteroidMotion::Static) continue;
        if (asteroid.motion == AsteroidMotion::Inertial) {
            asteroid.body.position += asteroid.body.velocity * dt;
            asteroid.body.angle = normalizeAngle(asteroid.body.angle
                + asteroid.body.angularVelocity * dt);
            continue;
        }
        asteroid.body.clearAccumulators();
        asteroid.body.applyForce(gravityAccelerationAt(asteroid.body.position)
            * asteroid.body.mass);
        asteroid.body.integrate(dt);
    }
}

void Simulation::resolveCollisions() {
    for (auto& missile : missiles_) {
        if (!missile.alive) continue;
        for (auto& asteroid : asteroids_) {
            if (!asteroid.alive || !missile.armed) continue;
            constexpr double proximityFuseRadius = 5.0;
            const double collisionDistance = missile.collisionRadius + asteroid.radius
                + proximityFuseRadius;
            const Vec2 relativeStart = missile.previousPosition - asteroid.previousPosition;
            const Vec2 relativeEnd = missile.body.position - asteroid.body.position;
            if (sweptRelativeCircleHit(relativeStart, relativeEnd, collisionDistance)) {
                missile.alive = false;
                asteroid.alive = false;
                score_ += 100;
                break;
            }
        }

        if (!missile.alive) continue;
        for (const auto& source : gravitySources_) {
            const double collisionDistance = source.radius + missile.collisionRadius;
            if ((missile.body.position - source.position).lengthSquared()
                <= collisionDistance * collisionDistance) {
                missile.alive = false;
                break;
            }
        }
    }

    if (spacecraft_.alive()) {
        for (const auto& source : gravitySources_) {
            const double collisionDistance = source.radius + spacecraft_.collisionRadius;
            if ((spacecraft_.body.position - source.position).lengthSquared()
                <= collisionDistance * collisionDistance) {
                spacecraft_.hitPoints = 0.0;
            }
        }
    }

    for (auto& asteroid : asteroids_) {
        if (!asteroid.alive) continue;
        for (const auto& source : gravitySources_) {
            const double collisionDistance = source.radius + asteroid.radius;
            if ((asteroid.body.position - source.position).lengthSquared()
                <= collisionDistance * collisionDistance) {
                asteroid.alive = false;
            }
        }
    }

    if (!spacecraft_.alive()) return;
    for (auto& asteroid : asteroids_) {
        if (!asteroid.alive) continue;
        Vec2 delta = spacecraft_.body.position - asteroid.body.position;
        const double combinedRadius = spacecraft_.collisionRadius + asteroid.radius;
        const double distanceSquared = delta.lengthSquared();
        if (distanceSquared >= combinedRadius * combinedRadius) continue;

        const double distance = std::sqrt(std::max(distanceSquared, 1e-12));
        const Vec2 normal = distance > 1e-6 ? delta / distance : Vec2{1.0, 0.0};
        const double inverseShipMass = 1.0 / spacecraft_.body.mass;
        const double inverseAsteroidMass = asteroid.motion == AsteroidMotion::Static
            ? 0.0 : 1.0 / asteroid.body.mass;
        const double inverseMassSum = inverseShipMass + inverseAsteroidMass;
        const Vec2 relativeVelocity = spacecraft_.body.velocity - asteroid.body.velocity;
        const double normalVelocity = dot(relativeVelocity, normal);

        if (normalVelocity < 0.0 && inverseMassSum > 0.0) {
            constexpr double restitution = 0.30;
            const double impulseMagnitude = -(1.0 + restitution) * normalVelocity
                / inverseMassSum;
            spacecraft_.body.velocity += normal * (impulseMagnitude * inverseShipMass);
            if (inverseAsteroidMass > 0.0) {
                asteroid.body.velocity -= normal * (impulseMagnitude * inverseAsteroidMass);
            }

            if (simulationTime_ - asteroid.lastShipHitTime > 0.35) {
                const double reducedMass = 1.0 / inverseMassSum;
                const double impactEnergy = 0.5 * reducedMass
                    * normalVelocity * normalVelocity;
                const double damage = clamp(impactEnergy / 50'000.0, 0.0, 100.0);
                spacecraft_.hitPoints = std::max(0.0, spacecraft_.hitPoints - damage);
                asteroid.lastShipHitTime = simulationTime_;
            }
        }

        const double penetration = combinedRadius - distance;
        if (penetration > 0.0 && inverseMassSum > 0.0) {
            spacecraft_.body.position += normal
                * (penetration * inverseShipMass / inverseMassSum);
            if (inverseAsteroidMass > 0.0) {
                asteroid.body.position -= normal
                    * (penetration * inverseAsteroidMass / inverseMassSum);
            }
        }
    }
}

void Simulation::removeDeadEntities() {
    if (selectedTarget_ && !targetExists(*selectedTarget_)) selectedTarget_.reset();
    missiles_.erase(std::remove_if(missiles_.begin(), missiles_.end(),
        [](const Missile& missile) { return !missile.alive; }), missiles_.end());
    asteroids_.erase(std::remove_if(asteroids_.begin(), asteroids_.end(),
        [](const Asteroid& asteroid) { return !asteroid.alive; }), asteroids_.end());
}

FireResult Simulation::tryFire(MissileType type) {
    auto fail = [](const std::string& reason) {
        return FireResult{false, std::nullopt, reason};
    };

    if (!spacecraft_.alive()) return fail("Корабль уничтожен");
    if (spacecraft_.weaponCooldown > 0.0) return fail("Пусковая установка перезаряжается");
    if (type == MissileType::Standard && spacecraft_.standardAmmo <= 0) {
        return fail("Обычные ракеты закончились");
    }
    if (type == MissileType::Homing) {
        if (spacecraft_.homingAmmo <= 0) return fail("Самонаводящиеся ракеты закончились");
        if (!selectedTarget_ || !targetExists(*selectedTarget_)) return fail("Цель не выбрана");
        if (!selectedTargetInRange()) return fail("Цель вне дальности захвата");
    }

    Missile missile;
    missile.id = nextId();
    missile.type = type;
    missile.body.position = spacecraft_.body.position;
    missile.previousPosition = missile.body.position;
    missile.body.velocity = spacecraft_.body.velocity;
    missile.body.angle = spacecraft_.body.angle;
    missile.collisionRadius = type == MissileType::Standard ? 1.7 : 2.1;

    if (type == MissileType::Standard) {
        missile.dryMass = 120.0;
        missile.fuelMass = 130.0;
        missile.maximumThrust = 20'000.0;
        missile.specificImpulse = 280.0;
        --spacecraft_.standardAmmo;
        spacecraft_.weaponCooldown = 0.35;
        missile.guidanceState = GuidanceState::None;
    } else {
        missile.dryMass = 190.0;
        missile.fuelMass = 210.0;
        missile.maximumThrust = 30'000.0;
        missile.specificImpulse = 300.0;
        missile.target = selectedTarget_;
        missile.guidanceState = GuidanceState::Tracking;
        --spacecraft_.homingAmmo;
        spacecraft_.weaponCooldown = 0.70;
    }
    missile.body.mass = missile.totalMass();
    missile.body.inertia = 0.5 * missile.body.mass
        * missile.collisionRadius * missile.collisionRadius;
    missiles_.push_back(missile);

    spacecraft_.body.mass = spacecraft_.totalMass();
    spacecraft_.body.inertia = spacecraft_.momentOfInertia();
    spacecraft_.hatchTimer = 0.35;
    return {true, missile.id, {}};
}

TargetSelectionResult Simulation::selectTarget(const Vec2& worldPosition, double radius) {
    const Asteroid* nearest = nullptr;
    double nearestDistanceSquared = radius * radius;
    for (const auto& asteroid : asteroids_) {
        if (!asteroid.alive) continue;
        const double distanceSquared = (asteroid.body.position - worldPosition).lengthSquared();
        const double allowedRadius = radius + asteroid.radius;
        if (distanceSquared <= allowedRadius * allowedRadius
            && (!nearest || distanceSquared < nearestDistanceSquared)) {
            nearest = &asteroid;
            nearestDistanceSquared = distanceSquared;
        }
    }
    if (!nearest) {
        selectedTarget_.reset();
        return {TargetSelectionStatus::Empty, std::nullopt, 0.0};
    }

    return selectTarget(nearest->id);
}

TargetSelectionResult Simulation::selectTarget(EntityId targetId) {
    const Asteroid* target = findAsteroid(targetId);
    if (!target || !target->alive) {
        selectedTarget_.reset();
        return {TargetSelectionStatus::Empty, std::nullopt, 0.0};
    }
    const double distance = (target->body.position - spacecraft_.body.position).length();
    if (distance > constants::targetAcquisitionRange) {
        return {TargetSelectionStatus::OutOfRange, target->id, distance};
    }
    selectedTarget_ = target->id;
    return {TargetSelectionStatus::Acquired, target->id, distance};
}

void Simulation::clearTarget() {
    selectedTarget_.reset();
}

void Simulation::togglePanGravity() {
    if (gravitySources_.size() > 1) gravitySources_[1].enabled = !gravitySources_[1].enabled;
}

bool Simulation::panGravityEnabled() const {
    return gravitySources_.size() > 1 && gravitySources_[1].enabled;
}

const Missile* Simulation::findMissile(EntityId id) const {
    const auto it = std::find_if(missiles_.begin(), missiles_.end(),
        [id](const Missile& missile) { return missile.id == id && missile.alive; });
    return it == missiles_.end() ? nullptr : &*it;
}

double Simulation::selectedTargetDistance() const {
    if (!selectedTarget_) return 0.0;
    const Asteroid* target = findAsteroid(*selectedTarget_);
    return target ? (target->body.position - spacecraft_.body.position).length() : 0.0;
}

bool Simulation::selectedTargetInRange() const {
    return selectedTarget_ && targetExists(*selectedTarget_)
        && selectedTargetDistance() <= constants::targetAcquisitionRange;
}

Vec2 Simulation::gravityAccelerationAt(const Vec2& position, bool includeSaturn,
                                       bool includePan) const {
    Vec2 acceleration{};
    for (std::size_t i = 0; i < gravitySources_.size(); ++i) {
        if ((i == 0 && !includeSaturn) || (i == 1 && !includePan)) continue;
        const auto& source = gravitySources_[i];
        if (!source.enabled) continue;
        const Vec2 offset = source.position - position;
        const double softening = std::max(10.0, source.radius * 1e-6);
        const double softenedDistanceSquared = offset.lengthSquared() + softening * softening;
        const double inverseDistanceCubed = 1.0
            / (softenedDistanceSquared * std::sqrt(softenedDistanceSquared));
        acceleration += offset * (constants::gravitationalConstant * source.mass
            * inverseDistanceCubed);
    }
    return acceleration;
}

bool Simulation::targetExists(EntityId id) const {
    return findAsteroid(id) != nullptr;
}

bool Simulation::asteroidIsProtected(EntityId id) const {
    if (selectedTarget_ == id) return true;
    return std::any_of(missiles_.begin(), missiles_.end(), [id](const Missile& missile) {
        return missile.alive && missile.target == id;
    });
}

const Asteroid* Simulation::findAsteroid(EntityId id) const {
    const auto it = std::find_if(asteroids_.begin(), asteroids_.end(),
        [id](const Asteroid& asteroid) { return asteroid.id == id && asteroid.alive; });
    return it == asteroids_.end() ? nullptr : &*it;
}

Asteroid* Simulation::findAsteroid(EntityId id) {
    const auto it = std::find_if(asteroids_.begin(), asteroids_.end(),
        [id](const Asteroid& asteroid) { return asteroid.id == id && asteroid.alive; });
    return it == asteroids_.end() ? nullptr : &*it;
}

EntityId Simulation::nextId() {
    return nextEntityId_++;
}

} // namespace sim
