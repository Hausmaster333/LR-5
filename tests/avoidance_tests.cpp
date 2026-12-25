#include "model_fixture.hpp"
#include "sim/agents/agent_simulation.hpp"

#include <algorithm>
#include <iostream>
#include <stdexcept>

namespace {

using namespace sim;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

WorldDefinition encounter(Vec2 position, Vec2 velocity, Vec2 second, Vec2 other_velocity,
                          double activation = 1000, bool motor = true, bool radar = true) {
    WorldDefinition scene;
    Galaxy galaxy;
    galaxy.id = 1;
    StarSystem system;
    system.id = 2;
    CelestialBody star;
    star.id = 3;
    star.mass = 1e17;
    star.radius = 1e3;
    star.type = CelestialBodyType::Star;
    system.celestial_bodies.push_back(star);
    NavigationBeacon point;
    point.id = 6;
    point.parent_body_id = star.id;
    point.orbit.semi_major_axis = 1e7;
    point.activation_radius = activation;
    point.safe_exit_radius = 1;
    system.navigation_beacons.push_back(point);
    galaxy.star_systems.push_back(system);
    scene.universe.galaxies.push_back(galaxy);
    auto catalog = std::make_shared<PrototypeCatalog>();
    auto hull = model_fixture::vessel(*catalog);
    if (!radar) hull.replace<Sensors>(10000.0, 6000.0, false);
    hull.emplace<CollisionShape>(std::vector{CircleCollider{{}, 5}});
    if (motor) hull.mount("main", model_fixture::motor(*catalog, 2e6, 3000));
    const auto model = catalog->publish(std::move(hull));
    scene.catalog = catalog;
    const Vec2 origin{1e7, 0};
    scene.models.push_back({model, 4, 2, origin + position, velocity, 0, 0, {}});
    scene.models.push_back({model, 5, 2, origin + second, other_velocity, 0, 0, {}});
    return scene;
}

void assign(AgentSimulation& ai, std::uint32_t actor) {
    require(ai.assign(actor, {actor, agents::Role::Scout, 0, {6}}, 6), "scout assignment");
}

void pass(WorldDefinition scene, bool cooperative) {
    Simulation world(std::move(scene));
    AgentSimulation ai(world, {.indexed_wake = true, .scout_interval = 24, .idle_scout_sleep = true});
    assign(ai, 4);
    if (cooperative) assign(ai, 5);
    bool maneuver = false;
    bool thrust_seen = false;
    const auto* a = world.find_spacecraft(4);
    const auto* b = world.find_spacecraft(5);
    double closest = (a->body.position - b->body.position).length();
    const auto fuel = a->fuel_mass;
    const auto other_fuel = b->fuel_mass;
    for (unsigned tick = 0; tick < 1200; ++tick) {
        ai.tick(tick);
        const auto risk = ai.activity(4)->collision;
        if (risk) {
            require(risk->obstacle == 5 && risk->maneuvering, "wrong response");
            maneuver = true;
        }
        world.step(constants::fixed_time_step, {});
        const auto throttle = a->assisted_throttle;
        if (throttle.length() > 0) {
            thrust_seen = true;
            require(throttle.length() <= 1.000001 && (throttle * 2e6 - a->body.accumulated_force).length() < 1e-6,
                    "assist must report the applied force in world coordinates");
        }
        closest = std::min(closest, (a->body.position - b->body.position).length());
    }
    require(thrust_seen && a->assisted_throttle.length() == 0, "missing burn or stale plume during coast");
    require(maneuver && !ai.activity(4)->collision, "maneuver never started or never finished");
    require(closest > 10.01 && a->hit_points == 100 && b->hit_points == 100, "contact instead of avoidance");
    require(a->fuel_mass < fuel && (cooperative ? b->fuel_mass < other_fuel : b->fuel_mass == other_fuel),
            "incorrect fuel or authority");
    if (cooperative) require(ai.complete(4), "scout never resumed");
}

} // namespace

int main() try {
    {
        Simulation world(encounter({-60, 0}, {15, 0}, {60, 0}, {-15, 0}));
        AgentSimulation ai(world, {.indexed_wake = true});
        require(ai.attach(4, 6, WorkPolicy::Contracts) && !ai.attach(4, 6, WorkPolicy::Dispatch),
            "attach once without assignment");
        ai.tick(0);
        const auto crew = ai.activity(4);
        require(crew && crew->idle && !crew->complete && crew->need == CrewNeed::Collision &&
            crew->collision && crew->collision->maneuvering, "idle crew must avoid before first job");
        require(ai.request_control(4, agents::Controller::Player), "take idle control");
        ai.tick(1);
        require(!ai.activity(4)->collision, "old controller no longer steers");
    }
    pass(encounter({-60, 0}, {15, 0}, {60, 0}, {-15, 0}), true);
    pass(encounter({-60, 0}, {15, 0}, {0, -60}, {0, 15}), false);
    pass(encounter({-80, 0}, {25, 0}, {0, 0}, {15, 0}), false);
    pass(encounter({-60, 0}, {15, 250000}, {60, 0}, {-15, 250000}), false);
    {
        Simulation world(encounter({-60, 0}, {15, 0}, {60, 0}, {-15, 0}));
        AgentSimulation ai(world);
        assign(ai, 4);
        ai.tick(0);
        require(ai.activity(4)->collision.has_value(), "missed head-on risk");
        require(ai.request_control(4, agents::Controller::Player), "control transfer");
        ai.tick(1);
        world.step(constants::fixed_time_step, {});
        require(!ai.activity(4)->collision && world.find_spacecraft(4)->fuel_mass == 24000, "stale steering");
    }
    {
        Simulation world(encounter({-60, 0}, {15, 0}, {60, 0}, {-15, 0}, 1000, false));
        AgentSimulation ai(world);
        assign(ai, 4);
        ai.tick(0);
        const auto risk = ai.activity(4)->collision;
        require(risk && !risk->maneuvering && !ai.complete(4), "missing inability to maneuver");
    }
    for (const auto& scene : {encounter({0, 0}, {5, 0}, {20, 0}, {5, 0}),
                              encounter({0, 0}, {-5, 0}, {20, 0}, {5, 0}),
                              encounter({0, 0}, {20, 0}, {20, 12}, {0, 0}),
                              encounter({0, 0}, {5000, 0}, {11000, 0}, {0, 0})}) {
        Simulation world(scene);
        AgentSimulation ai(world);
        assign(ai, 4);
        ai.tick(0);
        require(!ai.activity(4)->collision, "false alarm or radar leak");
    }
    {
        Simulation world(encounter({-150, 0}, {0, 0.817}, {-60, 0}, {0, 0.817}, 15));
        AgentSimulation ai(world);
        assign(ai, 4);
        unsigned interruptions = 0;
        bool avoiding = false;
        for (unsigned tick = 0; tick < 6000 && !ai.complete(4); ++tick) {
            ai.tick(tick);
            const auto view = ai.activity(4);
            if (view->collision) {
                if (!avoiding) ++interruptions;
                require(view->cursor < view->steps.size() && view->steps[view->cursor].kind == agents::ActionKind::Approach,
                        "lost approach plan");
            }
            avoiding = view->collision.has_value();
            world.step(constants::fixed_time_step, {});
            require(world.find_spacecraft(4)->hit_points == 100, "hit obstacle during approach");
        }
        require(interruptions == 1, "oscillating between avoidance and approach");
        require(ai.complete(4), "approach did not resume and finish");
    }
    {
        auto scene = encounter({-60, 0}, {15, 0}, {60, 0}, {-15, 0});
        for (int lane = 1; lane <= 5; ++lane) {
            for (int side = 0; side < 2; ++side) {
                auto copy = scene.models[side];
                copy.id = 10 + 2 * lane + side;
                copy.position.y = lane * 24;
                scene.models.push_back(copy);
            }
        }
        Simulation world(std::move(scene));
        AgentSimulation ai(world);
        for (const auto& ship : world.spacecrafts()) assign(ai, ship.id);
        for (unsigned tick = 0; tick < 840; ++tick) {
            ai.tick(tick);
            world.step(constants::fixed_time_step, {});
            for (const auto& ship : world.spacecrafts())
                require(ship.hit_points == 100, "collision in opposing traffic");
        }
        for (const auto& ship : world.spacecrafts()) require(ai.complete(ship.id), "convoy stalled");
    }
    {
        auto scene = encounter({0, 0}, {20, 0}, {90, 0}, {0, 0});
        Asteroid rock;
        rock.id = 7;
        rock.current_system_id = 2;
        rock.motion = AsteroidMotion::Inertial;
        rock.body.position = {1e7 + 50, 0};
        rock.body.mass = rock.body.inertia = 1000;
        scene.asteroids.push_back(rock);
        Simulation world(std::move(scene));
        AgentSimulation ai(world);
        assign(ai, 4);
        ai.tick(0);
        const auto risk = ai.activity(4)->collision;
        require(risk && risk->obstacle == rock.id && risk->maneuvering, "ignored earlier asteroid impact");
    }
    {
        auto scene = encounter({0, 0}, {20, 0}, {90, 0}, {0, 0});
        auto& systems = scene.universe.galaxies.front().star_systems;
        auto remote = systems.front();
        remote.id = 7;
        remote.celestial_bodies.front().id = 8;
        remote.navigation_beacons.clear();
        systems.push_back(remote);
        scene.models[1].system = 7;
        Simulation world(std::move(scene));
        AgentSimulation ai(world);
        assign(ai, 4);
        ai.tick(0);
        require(!ai.activity(4)->collision, "maneuver in response to remote ship");
    }
    {
        Simulation world(encounter({0, 0}, {20, 0}, {90, 0}, {0, 0}));
        {
            AgentSimulation ai(world);
            assign(ai, 4);
            ai.tick(0);
            Simulation copy(world);
            copy.step(constants::fixed_time_step, {});
            require(copy.find_spacecraft(4)->fuel_mass == 24000, "snapshot inherited pilot command");
        }
        world.step(constants::fixed_time_step, {});
        require(world.find_spacecraft(4)->fuel_mass == 24000, "command survived controller");
    }
    {
        Simulation world(encounter({0, 0}, {20, 0}, {90, 0}, {}, 1000, true, false));
        AgentSimulation ai(world);
        assign(ai, 4);
        ai.tick(0);
        require(!ai.activity(4)->collision, "disabled radar still detects ships");
    }
    {
        auto scene = encounter({}, {-20, 0}, {}, {});
        scene.models.front().position = {1060, 0};
        Simulation world(std::move(scene));
        AgentSimulation ai(world);
        assign(ai, 4);
        ai.tick(0);
        const auto risk = ai.activity(4)->collision;
        require(risk && risk->obstacle == 3 && risk->maneuvering, "ignored celestial surface");
    }
    {
        auto scene = encounter({}, {25, 0}, {500, 0}, {});
        auto catalog = std::make_shared<PrototypeCatalog>();
        auto ship = model_fixture::vessel(*catalog);
        ship.emplace<CollisionShape>(std::vector{CircleCollider{{}, 5}});
        ship.mount("main", model_fixture::motor(*catalog, 2e6));
        scene.models.front().model = catalog->publish(std::move(ship));
        const auto depot = model_fixture::station(*catalog, 1800, true, {{{-420, 0}, 15}});
        scene.models.back() = model_fixture::orbit(depot, 5, {1e7 + 500, 0});
        scene.catalog = catalog;
        Simulation world(std::move(scene));
        AgentSimulation ai(world);
        assign(ai, 4);
        ai.tick(0);
        const auto risk = ai.activity(4)->collision;
        require(risk && risk->obstacle == 5 && risk->maneuvering, "ignored offset station collider");
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
