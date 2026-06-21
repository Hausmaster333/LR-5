#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sim {

double approach(double value, double target, double maximumDelta) {
    if (value < target) return std::min(value + maximumDelta, target);
    if (value > target) return std::max(value - maximumDelta, target);
    return target;
}

double randomRange(std::mt19937& random, double minimum, double maximum) {
    return std::uniform_real_distribution<double>(minimum, maximum)(random);
}

Vec2 limited(const Vec2& value, double maximumLength) {
    const double length = value.length();
    return length > maximumLength && length > 1e-12
        ? value * (maximumLength / length) : value;
}

double distanceToRelativeSegmentSquared(const Vec2& start, const Vec2& end) {
    const Vec2 segment = end - start;
    const double lengthSquared = segment.lengthSquared();
    if (lengthSquared <= 1e-12) return start.lengthSquared();
    const double parameter = clamp(-dot(start, segment) / lengthSquared, 0.0, 1.0);
    return (start + segment * parameter).lengthSquared();
}

std::optional<double> segmentCircleEntry(const Vec2& start, const Vec2& end,
                                         double radius) {
    if (start.lengthSquared() <= radius * radius) return 0.0;
    const Vec2 delta = end - start;
    const double a = delta.lengthSquared();
    if (a <= 1e-12) return std::nullopt;
    const double b = 2.0 * dot(start, delta);
    const double c = start.lengthSquared() - radius * radius;
    const double discriminant = b * b - 4.0 * a * c;
    if (discriminant < 0.0) return std::nullopt;
    const double root = std::sqrt(discriminant);
    const double first = (-b - root) / (2.0 * a);
    const double second = (-b + root) / (2.0 * a);
    if (first >= 0.0 && first <= 1.0) return first;
    if (second >= 0.0 && second <= 1.0) return second;
    return std::nullopt;
}

Vec2 pointVelocity(const RigidBody2D& body, const Vec2& worldPoint) {
    return body.velocity + perpendicular(worldPoint - body.position) * body.angularVelocity;
}

bool dockCompatible(DockClass required, DockClass offered) {
    return static_cast<int>(offered) >= static_cast<int>(required);
}

double angleOf(const Vec2& direction) {
    return std::atan2(direction.y, direction.x);
}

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
    velocity += accumulatedForce / mass * dt;
    position += velocity * dt;
    angularVelocity += accumulatedTorque / inertia * dt;
    angle = normalizeAngle(angle + angularVelocity * dt);
}

double Engine::massFlowAtFullThrust() const {
    return specificImpulse > 0.0
        ? maximumThrust / (specificImpulse * constants::standardGravity) : 0.0;
}

double Spacecraft::totalMass() const {
    return dryMass + fuelMass
        + standardAmmo * constants::standardMissileWetMass
        + homingAmmo * constants::homingMissileWetMass
        + railgunAmmo * constants::railgunProjectileMass;
}

double Spacecraft::momentOfInertia() const {
    const double ammunitionMass = standardAmmo * constants::standardMissileWetMass
        + homingAmmo * constants::homingMissileWetMass
        + railgunAmmo * constants::railgunProjectileMass;
    const double hull = dryMass * (length * length + width * width) / 12.0;
    const double fuel = fuelMass * (0.45 * length * 0.45 * length
        + 0.35 * width * 0.35 * width) / 12.0;
    const double ammunition = ammunitionMass * (0.3 * length * 0.3 * length
        + 0.25 * width * 0.25 * width) / 12.0;
    return std::max(1.0, hull + fuel + ammunition);
}

Vec2 Spacecraft::sternPoint() const {
    return body.position - rotated({length * 0.5, 0.0}, body.angle);
}

bool Spacecraft::supportsWeapon(WeaponType type) const {
    return type != WeaponType::Railgun || spacecraftClass == SpacecraftClass::HeavyCruiser;
}

double Missile::massFlowAtFullThrust() const {
    return specificImpulse > 0.0
        ? maximumThrust / (specificImpulse * constants::standardGravity) : 0.0;
}

Vec2 OrbitalStation::worldPoint(const Vec2& localPoint) const {
    return body.position + rotated(localPoint, body.angle);
}

Vec2 OrbitalStation::worldDirection(const Vec2& localDirection) const {
    return rotated(localDirection, body.angle).normalized();
}

double OrbitalStation::compositeMass(const std::vector<Spacecraft>& ships) const {
    double result = dryMass;
    for (const auto& ship : ships) if (ship.docked()) result += ship.totalMass();
    return result;
}

double OrbitalStation::compositeInertia(const std::vector<Spacecraft>& ships) const {
    double result = dryMass * (width * width + height * height) / 12.0;
    for (const auto& ship : ships) {
        if (!ship.docked() || !ship.dockedPort || *ship.dockedPort >= ports.size()) continue;
        const Vec2 offset = ports[*ship.dockedPort].localPosition;
        result += ship.momentOfInertia() + ship.totalMass() * offset.lengthSquared();
    }
    return result;
}

Simulation::Simulation(std::uint32_t seed) { reset(seed); }

void Simulation::reset(std::uint32_t seed) {
    seed_ = seed;
    random_.seed(seed_);
    nextEntityId_ = 1;
    simulationTime_ = 0.0;
    score_ = 0;
    spacecrafts_.clear();
    missiles_.clear();
    projectiles_.clear();
    asteroids_.clear();
    gravitySources_.clear();
    telemetry_ = {};
    stationTelemetry_ = {};
    events_.clear();
    lastAsteroidMaintenanceTime_ = -1000.0;

    initializeReferenceFrame();
    initializeStation();
    initializeSpacecrafts();
    updateGravitySources();
    generateAsteroids();
}

void Simulation::initializeReferenceFrame() {
    const double mu = constants::gravitationalConstant * constants::saturnMass;
    panAngularVelocity_ = std::sqrt(mu / std::pow(constants::panOrbitalRadius, 3.0));
    initialShipWorldPosition_ = {constants::panOrbitalRadius, 200'000.0};
    const double orbitalRadius = initialShipWorldPosition_.length();
    referenceFrameVelocity_ = perpendicular(initialShipWorldPosition_).normalized()
        * std::sqrt(mu / orbitalRadius);
    initialStationWorldPosition_ = initialShipWorldPosition_
        + referenceFrameVelocity_.normalized() * 6'000.0;
    stationAngularVelocity_ = std::sqrt(mu
        / std::pow(initialStationWorldPosition_.length(), 3.0));

    gravitySources_.push_back({"Saturn", {}, constants::saturnMass,
                               constants::saturnMeanRadius, true});
    gravitySources_.push_back({"Pan", {}, constants::panMass,
                               constants::panMeanRadius, true});
}

void Simulation::initializeStation() {
    station_ = {};
    station_.id = nextId();
    station_.dryMass = constants::stationDryMass;
    station_.body.position = initialStationWorldPosition_ - initialShipWorldPosition_;
    station_.body.velocity = perpendicular(initialStationWorldPosition_).normalized()
        * std::sqrt(constants::gravitationalConstant * constants::saturnMass
                    / initialStationWorldPosition_.length()) - referenceFrameVelocity_;
    station_.body.mass = station_.dryMass;
    station_.body.inertia = station_.dryMass
        * (station_.width * station_.width + station_.height * station_.height) / 12.0;
    station_.desiredPosition = station_.body.position;
    station_.desiredVelocity = station_.body.velocity;
    station_.previousPosition = station_.body.position;

    station_.colliders = {
        {{0.0, 0.0}, 260.0}, {{-330.0, 0.0}, 235.0}, {{330.0, 0.0}, 235.0},
        {{-360.0, -250.0}, 145.0}, {{-360.0, 250.0}, 145.0},
        {{360.0, -250.0}, 145.0}, {{360.0, 250.0}, 145.0},
        {{-620.0, -305.0}, 75.0}, {{-620.0, 305.0}, 75.0},
        {{620.0, -305.0}, 75.0}, {{620.0, 305.0}, 75.0},
        {{0.0, -330.0}, 75.0}, {{0.0, 330.0}, 75.0}
    };
    station_.ports = {
        {0, "S-1", DockClass::Small, {-680.0, -195.0}, {-1.0, 0.0}, 80.0, {}}, // Нижний док на правой части
        {1, "S-2", DockClass::Small, {-680.0, 195.0}, {-1.0, 0.0}, 80.0, {}}, // Верхний док на правой части
        {2, "S-3", DockClass::Small, {-140.0, -250.0}, {0.0, -1.0}, 80.0, {}}, // Левый док на нижней части
        {3, "S-4", DockClass::Small, {95.0, -250.0}, {0.0, -1.0}, 80.0, {}}, // Правый док на нижней части
        {4, "S-5", DockClass::Small, {-140.0, 240.0}, {0.0, 1.0}, 80.0, {}}, // Левый док на верхней части
        {5, "S-6", DockClass::Small, {103.0, 240.0}, {0.0, 1.0}, 80.0, {}}, // Правый док на верхней части        
        {6, "M-1", DockClass::Medium, {-630.0, -7.0}, {-1.0, 0.0}, 250.0, {}}, // Центральный док на правой части
        {7, "M-2", DockClass::Medium, {-18.0, 340.0}, {0.0, 1.0}, 250.0, {}}, // Центральный док на верхней части
        {8, "M-3", DockClass::Medium, {-18.0, -330.0}, {0.0, -1.0}, 250.0, {}}, // Центральный док на верхней части
        {9, "H-1", DockClass::Heavy, {680.0, 0.0}, {1.0, 0.0}, 500.0, {}} // Центральный док на правой части
    };
}

void Simulation::initializeSpacecrafts() {
    Spacecraft interceptor;
    interceptor.id = nextId();
    interceptor.name = "INTERCEPTOR";
    interceptor.collisionRadius = 15.0;
    interceptor.engines = {
        {"Central", EngineRole::Main, {-11.4, 0.0}, 700'000.0, 450.0,
         0.0, 15.0 * constants::pi / 180.0},
        {"Left", EngineRole::Left, {-11.2, 4.5}, 160'000.0, 450.0},
        {"Right", EngineRole::Right, {-11.2, -4.5}, 160'000.0, 450.0}
    };
    interceptor.body.mass = interceptor.totalMass();
    interceptor.body.inertia = interceptor.momentOfInertia();

    interceptor.dockingState = DockingState::Docked;
    interceptor.dockedPort = 2;
    interceptor.body.angle = angleOf(station_.worldDirection(station_.ports[2].outwardNormal));
    interceptor.body.position = station_.worldPoint(station_.ports[2].localPosition)
        + station_.worldDirection(station_.ports[2].outwardNormal) * (interceptor.length * 0.5);
    interceptor.body.velocity = pointVelocity(station_.body,
        station_.worldPoint(station_.ports[2].localPosition));
    interceptor.previousPosition = interceptor.body.position;
    station_.ports[2].occupiedShip = interceptor.id;

    spacecrafts_.push_back(interceptor);
    activeSpacecraftId_ = interceptor.id;

    Spacecraft cruiser;
    cruiser.id = nextId();
    cruiser.spacecraftClass = SpacecraftClass::HeavyCruiser;
    cruiser.name = "HEAVY CRUISER";
    cruiser.length = 250.0;
    cruiser.width = 100.0;
    cruiser.dryMass = 12'000'000.0;
    cruiser.fuelMass = cruiser.maximumFuelMass = 8'000'000.0;
    cruiser.standardAmmo = cruiser.maximumStandardAmmo = 40;
    cruiser.homingAmmo = cruiser.maximumHomingAmmo = 24;
    cruiser.railgunAmmo = cruiser.maximumRailgunAmmo = 300;
    cruiser.hitPoints = cruiser.maximumHitPoints = 1'000.0;
    cruiser.collisionRadius = 125.0;
    cruiser.engines = {
        {"Main upper", EngineRole::Main, {-97.0, 9.5}, 6'000'000.0, 480.0},
        {"Main lower", EngineRole::Main, {-97.0, -8.5}, 6'000'000.0, 480.0},
        {"Left upper", EngineRole::Left, {-97.0, 40.5}, 2'000'000.0, 480.0},
        {"Left lower", EngineRole::Left, {-97.0, 27.5}, 2'000'000.0, 480.0},
        {"Right upper", EngineRole::Right, {-97.0, -27.0}, 2'000'000.0, 480.0},
        {"Right lower", EngineRole::Right, {-97.0, -40.0}, 2'000'000.0, 480.0}
    };
    cruiser.turrets = {{{-10.0, 21.0}}, {{-10.0, -21.0}}};
    cruiser.body.mass = cruiser.totalMass();
    cruiser.body.inertia = cruiser.momentOfInertia();

    cruiser.dockingState = DockingState::Docked;
    cruiser.dockedPort = 9;
    cruiser.body.angle = angleOf(station_.worldDirection(station_.ports[9].outwardNormal));
    cruiser.body.position = station_.worldPoint(station_.ports[9].localPosition)
        + station_.worldDirection(station_.ports[9].outwardNormal) * (cruiser.length * 0.5);
    cruiser.body.velocity = pointVelocity(station_.body,
        station_.worldPoint(station_.ports[9].localPosition));
    cruiser.previousPosition = cruiser.body.position;
    station_.ports[9].occupiedShip = cruiser.id;

    spacecrafts_.push_back(cruiser);
    station_.body.mass = station_.compositeMass(spacecrafts_);
    station_.body.inertia = station_.compositeInertia(spacecrafts_);
}

void Simulation::updateGravitySources() {
    const Vec2 frameOrigin = initialShipWorldPosition_
        + referenceFrameVelocity_ * simulationTime_;
    gravitySources_[0].position = -frameOrigin;
    const double panAngle = panAngularVelocity_ * simulationTime_;
    gravitySources_[1].position = {
        constants::panOrbitalRadius * std::cos(panAngle),
        constants::panOrbitalRadius * std::sin(panAngle)
    };
    gravitySources_[1].position -= frameOrigin;
}

void Simulation::generateAsteroids() {
    for (int i = 0; i < 20; ++i) {
        spawnAsteroid(AsteroidMotion::Static, activeSpacecraft().body.position, 280.0, 8'000.0);
        spawnAsteroid(AsteroidMotion::Inertial, activeSpacecraft().body.position, 280.0, 8'000.0);
        spawnAsteroid(AsteroidMotion::Gravitating, activeSpacecraft().body.position, 280.0, 8'000.0);
    }
}

void Simulation::spawnAsteroid(AsteroidMotion motion, const Vec2& anchor,
                               double minimumDistance, double maximumDistance) {
    Asteroid asteroid;
    asteroid.id = nextId();
    asteroid.motion = motion;
    asteroid.radius = randomRange(random_, 7.0, 22.0);
    asteroid.geometrySeed = random_();
    for (int attempt = 0; attempt < 16; ++attempt) {
        const double angle = randomRange(random_, 0.0, 2.0 * constants::pi);
        const double distance = randomRange(random_, minimumDistance, maximumDistance);
        asteroid.body.position = anchor + Vec2{std::cos(angle), std::sin(angle)} * distance;
        if (motion != AsteroidMotion::Static
            || (asteroid.body.position - station_.body.position).length()
                > station_.shieldRadius + asteroid.radius) break;
    }
    asteroid.previousPosition = asteroid.body.position;
    asteroid.body.mass = 50.0 * constants::pi * asteroid.radius * asteroid.radius;
    asteroid.body.inertia = 0.5 * asteroid.body.mass * asteroid.radius * asteroid.radius;
    asteroid.body.angle = randomRange(random_, -constants::pi, constants::pi);
    asteroid.body.angularVelocity = randomRange(random_, -0.25, 0.25);
    if (motion != AsteroidMotion::Static) {
        const double velocityAngle = randomRange(random_, 0.0, 2.0 * constants::pi);
        asteroid.body.velocity = Vec2{std::cos(velocityAngle), std::sin(velocityAngle)}
            * randomRange(random_, 8.0, 45.0);
    }
    asteroids_.push_back(asteroid);
}

void Simulation::maintainAsteroidField(Vec2 cameraPosition, double visibleWorldRadius) {
    if (visibleWorldRadius > 8'000.0
        || simulationTime_ - lastAsteroidMaintenanceTime_ < 0.5) return;
    lastAsteroidMaintenanceTime_ = simulationTime_;
    asteroids_.erase(std::remove_if(asteroids_.begin(), asteroids_.end(),
        [&](const Asteroid& asteroid) {
            return !asteroidIsProtected(asteroid.id)
                && (asteroid.body.position - cameraPosition).length() > 25'000.0;
        }), asteroids_.end());
    const auto localCount = static_cast<std::size_t>(std::count_if(
        asteroids_.begin(), asteroids_.end(), [&](const Asteroid& asteroid) {
            return (asteroid.body.position - cameraPosition).length() <= 12'000.0;
        }));
    const std::size_t required = localCount < constants::targetAsteroidPopulation
        ? constants::targetAsteroidPopulation - localCount : 0;
    const std::size_t available = asteroids_.size() < constants::maximumAsteroidPopulation
        ? constants::maximumAsteroidPopulation - asteroids_.size() : 0;
    const std::size_t count = std::min<std::size_t>({4, required, available});
    const double minimum = clamp(visibleWorldRadius + 250.0, 1'000.0, 8'000.0);
    for (std::size_t i = 0; i < count; ++i) {
        spawnAsteroid(static_cast<AsteroidMotion>(nextEntityId_ % 3), cameraPosition,
                      minimum, std::min(12'000.0, minimum + 4'000.0));
    }
}

void Simulation::step(double dt, const ControlState& controls) {
    if (dt <= 0.0) return;
    simulationTime_ += dt;
    updateGravitySources();
    updateStation(dt);
    updateSpacecrafts(dt, controls);
    updateMissiles(dt);
    updateProjectiles(dt);
    updateAsteroids(dt);
    resolveCollisions();
    resolveStationCollisions();
    removeDeadEntities();
    updateDockedShips(dt);
}

void Simulation::updateStation(double dt) {
    stationTelemetry_ = {};
    station_.body.mass = station_.compositeMass(spacecrafts_);
    station_.body.inertia = station_.compositeInertia(spacecrafts_);
    station_.body.clearAccumulators();
    for (auto& asteroid : asteroids_) {
        asteroid.body.clearAccumulators();
        asteroid.shieldAffected = false;
        asteroid.shieldForce = {};
    }

    station_.body.applyForce(gravityAccelerationAt(station_.body.position) * station_.body.mass);
    const double phase = stationAngularVelocity_ * simulationTime_;
    const Vec2 initialUnit = initialStationWorldPosition_.normalized();
    const Vec2 desiredWorldPosition = rotated(initialUnit, phase)
        * initialStationWorldPosition_.length();
    const Vec2 desiredWorldVelocity = perpendicular(desiredWorldPosition).normalized()
        * std::sqrt(constants::gravitationalConstant * constants::saturnMass
                    / desiredWorldPosition.length());
    const Vec2 frameOrigin = initialShipWorldPosition_
        + referenceFrameVelocity_ * simulationTime_;
    station_.desiredPosition = desiredWorldPosition - frameOrigin;
    station_.desiredVelocity = desiredWorldVelocity - referenceFrameVelocity_;
    const Vec2 correctionAcceleration = limited(
        (station_.desiredPosition - station_.body.position) * 0.00002
        + (station_.desiredVelocity - station_.body.velocity) * 0.004, 0.005);
    stationTelemetry_.stationkeepingForce = correctionAcceleration * station_.body.mass;
    station_.body.applyForce(stationTelemetry_.stationkeepingForce);
    const double angularAcceleration = clamp(
        normalizeAngle(station_.desiredAngle - station_.body.angle) * 0.0004
        - station_.body.angularVelocity * 0.02, -0.0005, 0.0005);
    stationTelemetry_.stationkeepingTorque = angularAcceleration * station_.body.inertia;
    station_.body.accumulatedTorque += stationTelemetry_.stationkeepingTorque;

    for (auto& asteroid : asteroids_) {
        if (!asteroid.alive || asteroid.motion == AsteroidMotion::Static) continue;
        const Vec2 offset = asteroid.body.position - station_.body.position;
        const double distance = offset.length();
        if (distance >= station_.shieldRadius || distance <= 1e-6) continue;
        const Vec2 normal = offset / distance;
        const Vec2 relativeVelocity = asteroid.body.velocity - station_.body.velocity;
        const double penetration = 1.0 - distance / station_.shieldRadius;
        const Vec2 acceleration = limited(normal * (65.0 * penetration)
            - relativeVelocity * 0.75, 50.0);
        const Vec2 force = acceleration * asteroid.body.mass;
        asteroid.body.applyForce(force);
        asteroid.shieldForce += force;
        station_.body.applyForceAtPoint(-force, asteroid.body.position);
        stationTelemetry_.shieldReactionForce -= force;
        ++stationTelemetry_.shieldContacts;
        asteroid.shieldAffected = true;
    }
    station_.previousPosition = station_.body.position;
    station_.body.integrate(dt);
}

void Simulation::updateSpacecrafts(double dt, const ControlState& controls) {
    telemetry_ = {};
    for (auto& ship : spacecrafts_) {
        if (ship.docked()) {
            for (auto& engine : ship.engines) engine.active = false, engine.actualThrust = 0.0;
            continue;
        }
        ship.body.mass = ship.totalMass();
        ship.body.inertia = ship.momentOfInertia();
        ship.body.clearAccumulators();
        const bool controlled = ship.id == activeSpacecraftId_ && ship.alive();

        for (auto& engine : ship.engines) {
            bool forwardCommand = false;
            if (engine.role == EngineRole::Main) forwardCommand = controls.centralEngine;
            if (engine.role == EngineRole::Left) forwardCommand = controls.leftEngine;
            if (engine.role == EngineRole::Right) forwardCommand = controls.rightEngine;
            engine.reversing = controlled && controls.retroEngine && engine.reverseCapable;
            engine.active = controlled && (engine.reversing || forwardCommand);
            if (engine.maximumGimbal > 0.0) {
                double target = 0.0;
                if (controlled && controls.gimbalLeft != controls.gimbalRight) {
                    target = controls.gimbalLeft ? engine.maximumGimbal : -engine.maximumGimbal;
                }
                const double speed = (target == 0.0 ? 60.0 : 45.0)
                    * constants::pi / 180.0;
                engine.gimbalAngle = approach(engine.gimbalAngle, target, speed * dt);
            }
        }

        double requestedFlow = 0.0;
        for (const auto& engine : ship.engines) {
            if (engine.active) requestedFlow += engine.massFlowAtFullThrust()
                * (engine.reversing ? engine.reverseThrustFactor : 1.0);
        }
        const double thrustScale = requestedFlow > 0.0 && ship.fuelMass > 0.0
            ? std::min(1.0, ship.fuelMass / (requestedFlow * dt)) : 0.0;
        const Vec2 saturn = gravityAccelerationAt(ship.body.position, true, false);
        const Vec2 pan = gravityAccelerationAt(ship.body.position, false, true);
        ship.body.applyForce((saturn + pan) * ship.body.mass);

        if (ship.dockingAssistPort && *ship.dockingAssistPort < station_.ports.size()) {
            const DockingPort& port = station_.ports[*ship.dockingAssistPort];
            if (!port.occupiedShip || *port.occupiedShip == ship.id) {
                const Vec2 portPosition = station_.worldPoint(port.localPosition);
                const Vec2 normal = station_.worldDirection(port.outwardNormal);
                const Vec2 targetPosition = portPosition + normal * (ship.length * 0.5);
                const Vec2 targetVelocity = pointVelocity(station_.body, portPosition);
                const double maximumAssistAcceleration = ship.spacecraftClass
                    == SpacecraftClass::HeavyCruiser ? 0.45 : 2.0;
                const Vec2 assistAcceleration = limited(
                    (targetPosition - ship.body.position) * 0.12
                    + (targetVelocity - ship.body.velocity) * 0.85,
                    maximumAssistAcceleration);
                ship.body.applyForce(assistAcceleration * ship.body.mass);
                const double targetAngle = angleOf(normal);
                const double relativeAngularVelocity = ship.body.angularVelocity
                    - station_.body.angularVelocity;
                const double assistAngularAcceleration = clamp(
                    normalizeAngle(targetAngle - ship.body.angle) * 1.8
                    - relativeAngularVelocity * 1.2, -0.35, 0.35);
                ship.body.accumulatedTorque += assistAngularAcceleration * ship.body.inertia;
            } else {
                ship.dockingAssistPort.reset();
            }
        }

        for (auto& engine : ship.engines) {
            const double commandFactor = engine.reversing ? engine.reverseThrustFactor : 1.0;
            engine.actualThrust = engine.active
                ? engine.maximumThrust * commandFactor * thrustScale : 0.0;
            if (engine.actualThrust <= 0.0) continue;
            const double baseAngle = ship.body.angle
                + (engine.reversing ? constants::pi : 0.0)
                + engine.gimbalAngle;
            const Vec2 force = rotated({engine.actualThrust, 0.0}, baseAngle);
            ship.body.applyForceAtPoint(force,
                ship.body.position + rotated(engine.localPosition, ship.body.angle));
        }
        ship.fuelMass = std::max(0.0, ship.fuelMass - requestedFlow * thrustScale * dt);
        updateTurrets(dt, ship);

        if (ship.id == activeSpacecraftId_) {
            telemetry_.netForce = ship.body.accumulatedForce;
            telemetry_.netTorque = ship.body.accumulatedTorque;
            telemetry_.acceleration = telemetry_.netForce / ship.body.mass;
            telemetry_.angularAcceleration = telemetry_.netTorque / ship.body.inertia;
            telemetry_.saturnAcceleration = saturn;
            telemetry_.panAcceleration = pan;
            for (const auto& engine : ship.engines) {
                if (engine.reversing) telemetry_.retroThrust += engine.actualThrust;
                else if (engine.role == EngineRole::Main) telemetry_.centralThrust += engine.actualThrust;
                else if (engine.role == EngineRole::Left) telemetry_.leftThrust += engine.actualThrust;
                else if (engine.role == EngineRole::Right) telemetry_.rightThrust += engine.actualThrust;
            }
        }
        ship.previousPosition = ship.body.position;
        ship.body.integrate(dt);

        if (ship.dockingAssistPort && *ship.dockingAssistPort < station_.ports.size()) {
            const DockingPort& port = station_.ports[*ship.dockingAssistPort];
            const Vec2 portPosition = station_.worldPoint(port.localPosition);
            const Vec2 normal = station_.worldDirection(port.outwardNormal);
            const double distance = (ship.sternPoint() - portPosition).length();
            const double relativeSpeed = (ship.body.velocity
                - pointVelocity(station_.body, portPosition)).length();
            const double orientationError = std::abs(normalizeAngle(
                ship.body.angle - angleOf(normal)));
            if (distance <= 25.0 && relativeSpeed <= 5.0
                && orientationError <= 12.0 * constants::pi / 180.0) {
                latchSpacecraft(ship, port.id);
            }
        }
        ship.hatchTimer = std::max(0.0, ship.hatchTimer - dt);
        ship.weaponCooldown = std::max(0.0, ship.weaponCooldown - dt);
        for (auto& turret : ship.turrets) {
            turret.muzzleFlashTimer = std::max(0.0, turret.muzzleFlashTimer - dt);
        }
    }
}

void Simulation::updateTurrets(double dt, Spacecraft& ship) {
    const Asteroid* target = ship.selectedTarget ? findAsteroid(*ship.selectedTarget) : nullptr;
    for (auto& turret : ship.turrets) {
        if (target) {
            const Vec2 turretPoint = ship.body.position + rotated(turret.localPosition, ship.body.angle);
            const Vec2 relative = target->body.position - turretPoint;
            const double flightTime = clamp(relative.length() / 2'500.0, 0.0, 8.0);
            const Vec2 aimPoint = target->body.position + target->body.velocity * flightTime;
            turret.desiredLocalAngle = normalizeAngle(angleOf(aimPoint - turretPoint) - ship.body.angle);
        }
        const double difference = normalizeAngle(turret.desiredLocalAngle - turret.localAngle);
        turret.localAngle = normalizeAngle(turret.localAngle
            + clamp(difference, -turret.maximumTurnRate * dt, turret.maximumTurnRate * dt));
        turret.aimError = std::abs(normalizeAngle(turret.desiredLocalAngle - turret.localAngle));
    }
}

void Simulation::updateMissiles(double dt) {
    for (auto& missile : missiles_) {
        if (!missile.alive) continue;
        missile.age += dt;
        missile.previousPosition = missile.body.position;
        if (missile.age >= 30.0) { missile.alive = false; continue; }
        missile.body.mass = missile.totalMass();
        missile.body.inertia = std::max(1.0, 0.5 * missile.body.mass
            * missile.collisionRadius * missile.collisionRadius);
        missile.body.clearAccumulators();
        const Vec2 missileGravity = gravityAccelerationAt(missile.body.position);
        missile.body.applyForce(missileGravity * missile.body.mass);
        double throttle = missile.type == MissileType::Standard ? 1.0 : 0.0;
        if (missile.type == MissileType::Homing) {
            if (missile.fuelMass <= 0.0) {
                missile.target.reset();
                missile.guidanceState = GuidanceState::Ballistic;
            } else if (missile.guidanceState == GuidanceState::Tracking) {
                const Asteroid* target = missile.target ? findAsteroid(*missile.target) : nullptr;
                if (!target || !missile.canTrack(target->body.position)) {
                    missile.target.reset();
                    missile.guidanceState = GuidanceState::Lost;
                } else {
                    const Vec2 r = target->body.position - missile.body.position;
                    const double distance = r.length();
                    if (distance > 1e-6) {
                        const Vec2 vRel = target->body.velocity - missile.body.velocity;
                        const double closing = std::max(0.0, -dot(vRel, r / distance));
                        const double maximumAcceleration = missile.maximumThrust / missile.body.mass;
                        double timeToGo = (-closing + std::sqrt(closing * closing
                            + 2.0 * maximumAcceleration * distance))
                            / std::max(maximumAcceleration, 1e-9);
                        timeToGo = clamp(timeToGo, 0.15, 8.0);
                        const Vec2 intercept = 2.0 * (r + vRel * timeToGo)
                            / (timeToGo * timeToGo);
                        const Vec2 targetAcceleration = target->motion == AsteroidMotion::Gravitating
                            ? gravityAccelerationAt(target->body.position) : Vec2{};
                        const Vec2 command = limited(targetAcceleration + intercept - missileGravity,
                                                     maximumAcceleration);
                        if (command.lengthSquared() > 1e-12) {
                            const double desired = angleOf(command);
                            const double difference = normalizeAngle(desired - missile.body.angle);
                            missile.body.angle = normalizeAngle(missile.body.angle
                                + clamp(difference, -constants::pi * dt, constants::pi * dt));
                            const double alignment = std::max(0.0,
                                std::cos(normalizeAngle(desired - missile.body.angle)));
                            throttle = clamp(command.length() / maximumAcceleration, 0.0, 1.0)
                                * alignment;
                        }
                    }
                }
            }
        }
        const double flow = missile.massFlowAtFullThrust();
        const double scale = missile.fuelMass > 0.0 && flow > 0.0
            ? std::min(throttle, missile.fuelMass / (flow * dt)) : 0.0;
        missile.actualThrust = missile.maximumThrust * scale;
        if (missile.actualThrust > 0.0) {
            missile.body.applyForce(rotated({missile.actualThrust, 0.0}, missile.body.angle));
            missile.fuelMass = std::max(0.0, missile.fuelMass - flow * scale * dt);
        }
        const Vec2 before = missile.body.position;
        missile.body.integrate(dt);
        missile.travelledDistance += (missile.body.position - before).length();
        const Spacecraft* owner = findSpacecraft(missile.ownerShipId);
        const double clearance = owner ? std::max(owner->length, owner->width) * 0.6 : 20.0;
        missile.armed = missile.armed || missile.travelledDistance > clearance;
    }
}

void Simulation::updateProjectiles(double dt) {
    for (auto& projectile : projectiles_) {
        if (!projectile.alive) continue;
        projectile.age += dt;
        projectile.previousPosition = projectile.body.position;
        if (projectile.age >= 8.0) { projectile.alive = false; continue; }
        projectile.body.clearAccumulators();
        projectile.body.applyForce(gravityAccelerationAt(projectile.body.position)
                                   * projectile.body.mass);
        projectile.body.integrate(dt);
    }
}

void Simulation::updateAsteroids(double dt) {
    for (auto& asteroid : asteroids_) {
        if (!asteroid.alive || asteroid.motion == AsteroidMotion::Static) continue;
        asteroid.previousPosition = asteroid.body.position;
        if (asteroid.motion == AsteroidMotion::Gravitating) {
            asteroid.body.applyForce(gravityAccelerationAt(asteroid.body.position)
                                    * asteroid.body.mass);
        }
        asteroid.body.integrate(dt);
    }
}

void Simulation::resolveCollisions() {
    for (auto& missile : missiles_) {
        if (!missile.alive || !missile.armed) continue;
        for (auto& asteroid : asteroids_) {
            if (!asteroid.alive) continue;
            if (sweptRelativeCircleHit(missile.previousPosition - asteroid.previousPosition,
                    missile.body.position - asteroid.body.position,
                    missile.collisionRadius + asteroid.radius + 5.0)) {
                missile.alive = false;
                asteroid.alive = false;
                pushEvent(SimulationEventType::AsteroidDestroyed,
                          asteroid.body.position, asteroid.body.velocity,
                          asteroid.id, asteroid.radius);
                score_ += 100;
                break;
            }
        }
    }
    for (auto& projectile : projectiles_) {
        if (!projectile.alive) continue;
        for (auto& asteroid : asteroids_) {
            if (!asteroid.alive) continue;
            if (sweptRelativeCircleHit(projectile.previousPosition - asteroid.previousPosition,
                    projectile.body.position - asteroid.body.position,
                    projectile.radius + asteroid.radius)) {
                projectile.alive = false;
                asteroid.alive = false;
                pushEvent(SimulationEventType::AsteroidDestroyed,
                          asteroid.body.position, asteroid.body.velocity,
                          asteroid.id, asteroid.radius);
                score_ += 100;
                break;
            }
        }
        if (!projectile.alive) continue;
        for (auto& ship : spacecrafts_) {
            if (!ship.alive() || ship.id == projectile.ownerShipId) continue;
            const Vec2 relativeStart = projectile.previousPosition - ship.body.position;
            const Vec2 relativeEnd = projectile.body.position - ship.body.position;
            if (sweptRelativeCircleHit(relativeStart, relativeEnd,
                                       projectile.radius + ship.collisionRadius)) {
                damageSpacecraft(ship, 80.0, projectile.body.position);
                projectile.alive = false;
                break;
            }
        }
    }
    for (auto& asteroid : asteroids_) {
        if (!asteroid.alive) continue;
        for (auto& ship : spacecrafts_) {
            if (!ship.alive() || ship.docked()) continue;
            const double sum = ship.collisionRadius + asteroid.radius;
            const Vec2 relativeStart = ship.previousPosition - asteroid.previousPosition;
            const Vec2 relativeEnd = ship.body.position - asteroid.body.position;
            if (!sweptRelativeCircleHit(relativeStart, relativeEnd, sum)
                || simulationTime_ - asteroid.lastShipHitTime < 0.4) continue;
            const double contactParameter = segmentCircleEntry(relativeStart, relativeEnd, sum)
                .value_or(1.0);
            const Vec2 contactOffset = relativeStart
                + (relativeEnd - relativeStart) * contactParameter;
            const Vec2 normal = contactOffset.length() > 1e-9
                ? contactOffset.normalized()
                : -(ship.body.velocity - asteroid.body.velocity).normalized();
            const Vec2 relativeVelocity = ship.body.velocity - asteroid.body.velocity;
            const double closing = -dot(relativeVelocity, normal);
            if (closing > 0.0) {
                const double reducedMass = ship.body.mass * asteroid.body.mass
                    / (ship.body.mass + asteroid.body.mass);
                const double impulseMagnitude = 1.25 * closing * reducedMass;
                const Vec2 impulse = normal * impulseMagnitude;
                ship.body.velocity += impulse / ship.body.mass;
                if (asteroid.motion != AsteroidMotion::Static) {
                    asteroid.body.velocity -= impulse / asteroid.body.mass;
                }
                damageSpacecraft(ship, 0.5 * reducedMass * closing * closing / 1.0e6,
                                 asteroid.body.position);
            }
            asteroid.lastShipHitTime = simulationTime_;
        }
    }
}

void Simulation::resolveStationCollisions() {
    auto sweptCollides = [&](const Vec2& start, const Vec2& end, double radius) {
        for (const auto& collider : station_.colliders) {
            const Vec2 center = station_.worldPoint(collider.localCenter);
            if (sweptRelativeCircleHit(start - center, end - center,
                                       radius + collider.radius)) return true;
        }
        return false;
    };

    // The force field has a physical swept boundary in addition to the gradual
    // repulsion force. A fast asteroid therefore cannot tunnel through it in
    // one fixed step.
    for (auto& asteroid : asteroids_) {
        if (!asteroid.alive || asteroid.motion == AsteroidMotion::Static) continue;
        const double boundaryRadius = station_.shieldRadius + asteroid.radius;
        const Vec2 relativeStart = asteroid.previousPosition - station_.previousPosition;
        const Vec2 relativeEnd = asteroid.body.position - station_.body.position;
        const auto entry = segmentCircleEntry(relativeStart, relativeEnd, boundaryRadius);
        if (!entry && relativeEnd.lengthSquared() >= boundaryRadius * boundaryRadius) continue;

        const double parameter = entry.value_or(1.0);
        Vec2 contactOffset = relativeStart + (relativeEnd - relativeStart) * parameter;
        if (contactOffset.lengthSquared() <= 1e-12) contactOffset = relativeEnd;
        const Vec2 normal = contactOffset.lengthSquared() > 1e-12
            ? contactOffset.normalized() : Vec2{1.0, 0.0};
        const Vec2 contactPoint = station_.body.position + normal * station_.shieldRadius;
        const Vec2 stationVelocity = pointVelocity(station_.body, contactPoint);
        const Vec2 relativeVelocity = asteroid.body.velocity - stationVelocity;
        const double inwardSpeed = dot(relativeVelocity, normal);
        if (inwardSpeed < 0.0) {
            const double inverseMass = 1.0 / asteroid.body.mass + 1.0 / station_.body.mass;
            const double impulseMagnitude = -(1.0 + 0.45) * inwardSpeed / inverseMass;
            const Vec2 impulse = normal * impulseMagnitude;
            asteroid.body.velocity += impulse / asteroid.body.mass;
            station_.body.velocity -= impulse / station_.body.mass;
            station_.body.angularVelocity -= cross(contactPoint - station_.body.position, impulse)
                / station_.body.inertia;
            pushEvent(SimulationEventType::ShieldImpact, contactPoint,
                      asteroid.body.velocity, asteroid.id,
                      std::max(1.0, -inwardSpeed));
        }
        asteroid.body.position = station_.body.position
            + normal * (boundaryRadius + 0.5);
        asteroid.shieldAffected = true;
        ++stationTelemetry_.shieldContacts;
    }

    // Composite station modules are a final solid barrier. This also handles
    // static asteroids and objects that started inside the shield volume.
    for (auto& asteroid : asteroids_) {
        if (!asteroid.alive || !sweptCollides(asteroid.previousPosition,
                asteroid.body.position, asteroid.radius)) continue;
        if (asteroid.motion != AsteroidMotion::Static) {
            station_.body.velocity += asteroid.body.velocity * asteroid.body.mass
                / station_.body.mass;
        }
        asteroid.alive = false;
        pushEvent(SimulationEventType::StationImpact, asteroid.body.position,
                  asteroid.body.velocity, asteroid.id, asteroid.radius);
    }
    for (auto& missile : missiles_) {
        if (!missile.alive || !sweptCollides(missile.previousPosition,
                missile.body.position, missile.collisionRadius)) continue;
        station_.body.velocity += missile.body.velocity * missile.body.mass / station_.body.mass;
        missile.alive = false;
    }
    for (auto& projectile : projectiles_) {
        if (!projectile.alive || !sweptCollides(projectile.previousPosition,
                projectile.body.position, projectile.radius)) continue;
        station_.body.velocity += projectile.body.velocity * projectile.body.mass / station_.body.mass;
        projectile.alive = false;
    }
    for (auto& ship : spacecrafts_) {
        if (!ship.alive() || ship.docked()
            || !sweptCollides(ship.previousPosition, ship.body.position,
                              ship.collisionRadius)) continue;
        const Vec2 offset = ship.body.position - station_.body.position;
        const Vec2 normal = offset.length() > 1e-9 ? offset.normalized() : Vec2{1.0, 0.0};
        const Vec2 relative = ship.body.velocity - station_.body.velocity;
        const double closing = -dot(relative, normal);
        if (closing <= 0.0) continue;
        const double reduced = ship.body.mass * station_.body.mass
            / (ship.body.mass + station_.body.mass);
        const Vec2 impulse = normal * (1.2 * closing * reduced);
        ship.body.velocity += impulse / ship.body.mass;
        station_.body.velocity -= impulse / station_.body.mass;
        damageSpacecraft(ship, 0.5 * reduced * closing * closing / 5.0e7,
                         ship.body.position - normal * ship.collisionRadius);
    }
}

void Simulation::removeDeadEntities() {
    missiles_.erase(std::remove_if(missiles_.begin(), missiles_.end(),
        [](const Missile& value) { return !value.alive; }), missiles_.end());
    projectiles_.erase(std::remove_if(projectiles_.begin(), projectiles_.end(),
        [](const Projectile& value) { return !value.alive; }), projectiles_.end());
    asteroids_.erase(std::remove_if(asteroids_.begin(), asteroids_.end(),
        [](const Asteroid& value) { return !value.alive; }), asteroids_.end());
    for (auto& ship : spacecrafts_) {
        if (ship.selectedTarget && !targetExists(*ship.selectedTarget)) ship.selectedTarget.reset();
    }
}

void Simulation::updateDockedShips(double dt) {
    for (auto& ship : spacecrafts_) {
        if (!ship.docked() || !ship.dockedPort || *ship.dockedPort >= station_.ports.size()) continue;
        const auto& port = station_.ports[*ship.dockedPort];
        const Vec2 normal = station_.worldDirection(port.outwardNormal);
        const Vec2 portPosition = station_.worldPoint(port.localPosition);
        ship.body.angle = angleOf(normal);
        ship.body.position = portPosition + normal * (ship.length * 0.5);
        ship.previousPosition = ship.body.position;
        ship.body.velocity = pointVelocity(station_.body, portPosition);
        ship.body.angularVelocity = station_.body.angularVelocity;
        ship.fuelMass = std::min(ship.maximumFuelMass,
            ship.fuelMass + ship.maximumFuelMass * 0.05 * dt);
        ship.standardSupplyProgress += 2.0 * dt;
        ship.homingSupplyProgress += 1.0 * dt;
        ship.shellSupplyProgress += 20.0 * dt;
        while (ship.standardSupplyProgress >= 1.0 && ship.standardAmmo < ship.maximumStandardAmmo) {
            ++ship.standardAmmo; ship.standardSupplyProgress -= 1.0;
        }
        while (ship.homingSupplyProgress >= 1.0 && ship.homingAmmo < ship.maximumHomingAmmo) {
            ++ship.homingAmmo; ship.homingSupplyProgress -= 1.0;
        }
        while (ship.shellSupplyProgress >= 1.0 && ship.railgunAmmo < ship.maximumRailgunAmmo) {
            ++ship.railgunAmmo; ship.shellSupplyProgress -= 1.0;
        }
        ship.body.mass = ship.totalMass();
        ship.body.inertia = ship.momentOfInertia();
    }
}

FireResult Simulation::tryFire(MissileType type) {
    return fireMissile(activeSpacecraft(), type);
}

FireResult Simulation::tryFire(WeaponType type) {
    Spacecraft& ship = activeSpacecraft();
    if (!ship.supportsWeapon(type)) return {false, {}, {}, "Weapon is unavailable on this ship"};
    if (type == WeaponType::Railgun) return fireRailgun(ship);
    return fireMissile(ship, type == WeaponType::StandardMissile
        ? MissileType::Standard : MissileType::Homing);
}

FireResult Simulation::fireMissile(Spacecraft& ship, MissileType type) {
    if (!ship.alive()) return {false, {}, {}, "Spacecraft destroyed"};
    if (ship.docked()) return {false, {}, {}, "Undock before firing"};
    if (ship.weaponCooldown > 0.0) return {false, {}, {}, "Launcher reloading"};
    if (type == MissileType::Standard && ship.standardAmmo <= 0)
        return {false, {}, {}, "No standard missiles"};
    if (type == MissileType::Homing) {
        if (ship.homingAmmo <= 0) return {false, {}, {}, "No homing missiles"};
        const Asteroid* target = ship.selectedTarget ? findAsteroid(*ship.selectedTarget) : nullptr;
        if (!target) return {false, {}, {}, "Select a target first"};
        if ((target->body.position - ship.body.position).length()
            > constants::targetAcquisitionRange) return {false, {}, {}, "Target is outside launch range"};
    }
    Missile missile;
    missile.id = nextId();
    missile.ownerShipId = ship.id;
    missile.type = type;
    const double hatchOffset = ship.spacecraftClass == SpacecraftClass::HeavyCruiser
        ? (ship.nextMissileHatch++ % 2 == 0 ? 12.0 : -12.0) : 0.0;
    missile.body.position = ship.body.position + rotated({0.0, hatchOffset}, ship.body.angle);
    missile.previousPosition = missile.body.position;
    missile.body.velocity = ship.body.velocity;
    missile.body.angle = ship.body.angle;
    if (type == MissileType::Standard) {
        missile.dryMass = 120.0; missile.fuelMass = 130.0;
        missile.maximumThrust = 20'000.0; missile.specificImpulse = 280.0;
        missile.guidanceState = GuidanceState::None;
        --ship.standardAmmo;
    } else {
        missile.dryMass = 190.0; missile.fuelMass = 210.0;
        missile.maximumThrust = 30'000.0; missile.specificImpulse = 300.0;
        missile.target = ship.selectedTarget;
        missile.guidanceState = GuidanceState::Tracking;
        --ship.homingAmmo;
    }
    missile.body.mass = missile.totalMass();
    missile.body.inertia = 0.5 * missile.body.mass
        * missile.collisionRadius * missile.collisionRadius;
    missiles_.push_back(missile);
    ship.body.mass = ship.totalMass();
    ship.hatchTimer = 0.65;
    ship.weaponCooldown = ship.spacecraftClass == SpacecraftClass::HeavyCruiser ? 0.35 : 0.55;
    return {true, missile.id, {}, {}};
}

FireResult Simulation::fireRailgun(Spacecraft& ship) {
    if (!ship.alive()) return {false, {}, {}, "Spacecraft destroyed"};
    if (ship.docked()) return {false, {}, {}, "Undock before firing"};
    if (ship.railgunAmmo <= 0) return {false, {}, {}, "No railgun shells"};
    if (ship.weaponCooldown > 0.0) return {false, {}, {}, "Railgun cycling"};
    const Asteroid* target = ship.selectedTarget ? findAsteroid(*ship.selectedTarget) : nullptr;
    if (!target) return {false, {}, {}, "Select a target first"};
    if (ship.turrets.empty()) return {false, {}, {}, "No railgun turret"};
    const std::size_t turretIndex = static_cast<std::size_t>(ship.nextTurret) % ship.turrets.size();
    GunTurret& turret = ship.turrets[turretIndex];
    if (turret.aimError > 2.0 * constants::pi / 180.0)
        return {false, {}, {}, "Turret is still aiming"};
    const double worldAngle = ship.body.angle + turret.localAngle;
    const Vec2 direction = rotated({1.0, 0.0}, worldAngle);
    const Vec2 turretPoint = ship.body.position + rotated(turret.localPosition, ship.body.angle);
    Projectile projectile;
    projectile.id = nextId();
    projectile.ownerShipId = ship.id;
    projectile.body.position = turretPoint + direction * 12.0;
    projectile.previousPosition = projectile.body.position;
    projectile.body.velocity = ship.body.velocity + direction * 2'500.0;
    projectile.body.angle = worldAngle;
    projectile.body.mass = constants::railgunProjectileMass;
    projectile.body.inertia = 20.0;
    projectiles_.push_back(projectile);
    const Vec2 impulse = -direction * (constants::railgunProjectileMass * 2'500.0);
    ship.body.velocity += impulse / ship.body.mass;
    ship.body.angularVelocity += cross(turretPoint - ship.body.position, impulse)
        / ship.body.inertia;
    --ship.railgunAmmo;
    ship.nextTurret = (ship.nextTurret + 1) % static_cast<int>(ship.turrets.size());
    ship.weaponCooldown = 0.25;
    turret.muzzleFlashTimer = 0.08;
    return {true, {}, projectile.id, {}};
}

DockClass Simulation::requiredDockClass(const Spacecraft& ship) const {
    if (ship.length <= 80.0) return DockClass::Small;
    if (ship.length <= 250.0) return DockClass::Medium;
    return DockClass::Heavy;
}

DockingSolution Simulation::dockingSolution() const {
    const Spacecraft& ship = activeSpacecraft();
    DockingSolution best;
    double bestDistance = std::numeric_limits<double>::max();
    const DockClass required = requiredDockClass(ship);
    for (const auto& port : station_.ports) {
        if (ship.dockingAssistPort && port.id != *ship.dockingAssistPort) continue;
        const bool compatible = dockCompatible(required, port.dockClass);
        const bool available = !port.occupiedShip || *port.occupiedShip == ship.id;
        if (!compatible || !available) continue;
        const Vec2 portPosition = station_.worldPoint(port.localPosition);
        const Vec2 normal = station_.worldDirection(port.outwardNormal);
        const double distance = (ship.sternPoint() - portPosition).length();
        if (distance >= bestDistance) continue;
        bestDistance = distance;
        best.hasPort = true;
        best.portId = port.id;
        best.dockClass = port.dockClass;
        best.distance = distance;
        best.relativeSpeed = (ship.body.velocity - pointVelocity(station_.body, portPosition)).length();
        best.orientationError = std::abs(normalizeAngle(ship.body.angle - angleOf(normal)));
        best.compatible = compatible;
        best.available = available;
        best.canDock = distance <= 25.0 && best.relativeSpeed <= 5.0
            && best.orientationError <= 12.0 * constants::pi / 180.0;
    }
    return best;
}

DockingResult Simulation::tryToggleDocking() {
    Spacecraft& ship = activeSpacecraft();
    if (!ship.alive()) return {false, false, "Разрушенный корабль не может стыковаться"};
    if (ship.docked()) {
        if (!ship.dockedPort || *ship.dockedPort >= station_.ports.size())
            return {false, true, "Некорректное состояние стыковки"};
        DockingPort& port = station_.ports[*ship.dockedPort];
        const Vec2 normal = station_.worldDirection(port.outwardNormal);
        const Vec2 portPosition = station_.worldPoint(port.localPosition);
        port.occupiedShip.reset();
        ship.dockingState = DockingState::Free;
        ship.dockedPort.reset();
        ship.dockingAssistPort.reset();
        ship.body.velocity = pointVelocity(station_.body, portPosition) + normal;
        ship.body.position += normal * 2.0;
        station_.body.mass = station_.compositeMass(spacecrafts_);
        station_.body.inertia = station_.compositeInertia(spacecrafts_);
        return {true, false, {}};
    }
    if (ship.dockingAssistPort) {
        ship.dockingAssistPort.reset();
        return {true, false, "Мягкий захват отключён", false};
    }
    const DockingSolution solution = dockingSolution();
    if (!solution.hasPort) return {false, false, "Нет совместимого свободного порта"};
    if (solution.canDock) {
        latchSpacecraft(ship, solution.portId);
        return {true, true, {}};
    }
    if (solution.distance <= 250.0 && solution.relativeSpeed <= 25.0
        && solution.orientationError <= 75.0 * constants::pi / 180.0) {
        ship.dockingAssistPort = solution.portId;
        return {true, false, "Мягкий захват включён — отпустите управление", true};
    }
    return {false, false,
        "Войдите кормой в коридор: до 250 м, 25 м/с и 75°"};
}

void Simulation::latchSpacecraft(Spacecraft& ship, std::size_t portId) {
    if (portId >= station_.ports.size()) return;
    DockingPort& port = station_.ports[portId];
    const double stationMassBefore = station_.body.mass;
    station_.body.velocity = (station_.body.velocity * stationMassBefore
        + ship.body.velocity * ship.totalMass()) / (stationMassBefore + ship.totalMass());
    port.occupiedShip = ship.id;
    ship.dockingState = DockingState::Docked;
    ship.dockedPort = portId;
    ship.dockingAssistPort.reset();
    station_.body.mass = station_.compositeMass(spacecrafts_);
    station_.body.inertia = station_.compositeInertia(spacecrafts_);
    updateDockedShips(0.0);
}

TargetSelectionResult Simulation::selectTarget(const Vec2& worldPosition, double radius) {
    const Asteroid* best = nullptr;
    double bestDistance = radius;
    for (const auto& asteroid : asteroids_) {
        const double distance = (asteroid.body.position - worldPosition).length();
        if (distance <= bestDistance) best = &asteroid, bestDistance = distance;
    }
    if (!best) { clearTarget(); return {TargetSelectionStatus::Empty, {}, 0.0}; }
    return selectTarget(best->id);
}

TargetSelectionResult Simulation::selectTarget(EntityId targetId) {
    const Asteroid* asteroid = findAsteroid(targetId);
    if (!asteroid) return {TargetSelectionStatus::Empty, {}, 0.0};
    const double distance = (asteroid->body.position - activeSpacecraft().body.position).length();
    if (distance > constants::targetAcquisitionRange)
        return {TargetSelectionStatus::OutOfRange, asteroid->id, distance};
    activeSpacecraft().selectedTarget = asteroid->id;
    return {TargetSelectionStatus::Acquired, asteroid->id, distance};
}

void Simulation::clearTarget() { activeSpacecraft().selectedTarget.reset(); }

void Simulation::setSelectedWeapon(WeaponType type) {
    if (activeSpacecraft().supportsWeapon(type)) activeSpacecraft().selectedWeapon = type;
}

void Simulation::setSelectedWeapon(MissileType type) {
    setSelectedWeapon(type == MissileType::Standard
        ? WeaponType::StandardMissile : WeaponType::HomingMissile);
}

void Simulation::cycleActiveSpacecraft() {
    if (spacecrafts_.empty()) return;
    const auto iterator = std::find_if(spacecrafts_.begin(), spacecrafts_.end(),
        [&](const Spacecraft& ship) { return ship.id == activeSpacecraftId_; });
    const auto next = iterator == spacecrafts_.end() || std::next(iterator) == spacecrafts_.end()
        ? spacecrafts_.begin() : std::next(iterator);
    activeSpacecraftId_ = next->id;
}

const Spacecraft& Simulation::activeSpacecraft() const {
    const Spacecraft* found = findSpacecraft(activeSpacecraftId_);
    return found ? *found : spacecrafts_.front();
}

Spacecraft& Simulation::activeSpacecraft() {
    Spacecraft* found = findSpacecraft(activeSpacecraftId_);
    return found ? *found : spacecrafts_.front();
}

const Spacecraft* Simulation::findSpacecraft(EntityId id) const {
    const auto iterator = std::find_if(spacecrafts_.begin(), spacecrafts_.end(),
        [id](const Spacecraft& ship) { return ship.id == id; });
    return iterator == spacecrafts_.end() ? nullptr : &*iterator;
}

Spacecraft* Simulation::findSpacecraft(EntityId id) {
    const auto iterator = std::find_if(spacecrafts_.begin(), spacecrafts_.end(),
        [id](const Spacecraft& ship) { return ship.id == id; });
    return iterator == spacecrafts_.end() ? nullptr : &*iterator;
}

Vec2 Simulation::gravityAccelerationAt(const Vec2& position, bool includeSaturn,
                                       bool includePan) const {
    Vec2 acceleration;
    for (std::size_t index = 0; index < gravitySources_.size(); ++index) {
        if ((index == 0 && !includeSaturn) || (index == 1 && !includePan)
            || !gravitySources_[index].enabled) continue;
        const Vec2 delta = gravitySources_[index].position - position;
        const double distanceSquared = std::max(delta.lengthSquared(),
            gravitySources_[index].radius * gravitySources_[index].radius);
        acceleration += delta.normalized()
            * (constants::gravitationalConstant * gravitySources_[index].mass / distanceSquared);
    }
    return acceleration;
}

void Simulation::togglePanGravity() {
    if (gravitySources_.size() > 1) gravitySources_[1].enabled = !gravitySources_[1].enabled;
}

bool Simulation::panGravityEnabled() const {
    return gravitySources_.size() > 1 && gravitySources_[1].enabled;
}

const Missile* Simulation::findMissile(EntityId id) const {
    const auto iterator = std::find_if(missiles_.begin(), missiles_.end(),
        [id](const Missile& missile) { return missile.id == id; });
    return iterator == missiles_.end() ? nullptr : &*iterator;
}

const Asteroid* Simulation::findAsteroid(EntityId id) const {
    const auto iterator = std::find_if(asteroids_.begin(), asteroids_.end(),
        [id](const Asteroid& asteroid) { return asteroid.id == id; });
    return iterator == asteroids_.end() ? nullptr : &*iterator;
}

Asteroid* Simulation::findAsteroid(EntityId id) {
    const auto iterator = std::find_if(asteroids_.begin(), asteroids_.end(),
        [id](const Asteroid& asteroid) { return asteroid.id == id; });
    return iterator == asteroids_.end() ? nullptr : &*iterator;
}

bool Simulation::targetExists(EntityId id) const { return findAsteroid(id) != nullptr; }

bool Simulation::asteroidIsProtected(EntityId id) const {
    for (const auto& ship : spacecrafts_) if (ship.selectedTarget == id) return true;
    return std::any_of(missiles_.begin(), missiles_.end(), [id](const Missile& missile) {
        return missile.alive && missile.target == id;
    });
}

double Simulation::selectedTargetDistance() const {
    const Asteroid* target = activeSpacecraft().selectedTarget
        ? findAsteroid(*activeSpacecraft().selectedTarget) : nullptr;
    return target ? (target->body.position - activeSpacecraft().body.position).length() : 0.0;
}

bool Simulation::selectedTargetInRange() const {
    return activeSpacecraft().selectedTarget
        && selectedTargetDistance() <= constants::targetAcquisitionRange;
}

void Simulation::damageSpacecraft(Spacecraft& ship, double damage,
                                  const Vec2& impactPosition) {
    if (!ship.alive() || damage <= 0.0) return;
    ship.hitPoints = std::max(0.0, ship.hitPoints - damage);
    if (ship.alive()) return;
    for (auto& engine : ship.engines) {
        engine.active = false;
        engine.actualThrust = 0.0;
        engine.reversing = false;
    }
    ship.dockingAssistPort.reset();
    pushEvent(SimulationEventType::SpacecraftDestroyed, impactPosition,
              ship.body.velocity, ship.id, ship.collisionRadius);
}

void Simulation::pushEvent(SimulationEventType type, const Vec2& position,
                           const Vec2& velocity, EntityId entityId, double magnitude) {
    if (events_.size() >= 1'024) events_.erase(events_.begin());
    events_.push_back({type, position, velocity, entityId, magnitude});
}

std::vector<SimulationEvent> Simulation::consumeEvents() {
    std::vector<SimulationEvent> result;
    result.swap(events_);
    return result;
}

EntityId Simulation::nextId() { return nextEntityId_++; }

} // namespace sim
