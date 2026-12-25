#include "sim/simulation.hpp"
#include "model_fixture.hpp"
#include <iostream>
#include <stdexcept>

namespace {

sim::WorldDefinition pair_scene(double gap, double speed, double offset = 0) {
    using namespace sim;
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
    galaxy.star_systems.push_back(system);
    scene.universe.galaxies.push_back(galaxy);
    auto catalog = std::make_shared<PrototypeCatalog>();
    auto hull = model_fixture::vessel(*catalog);
    hull.emplace<CollisionShape>(std::vector{CircleCollider{{0, offset}, 5}});
    auto id = catalog->publish(std::move(hull));
    scene.catalog = catalog;
    scene.models.push_back({id, 4, 2, {1e7, 0}, {speed, 0}, 0, 0, {}});
    scene.models.push_back({id, 5, 2, {1e7 + gap, 0}, {-speed, 0}, 0, 0, {}});
    return scene;
}

void check(bool valid, const char* message) {
    if (!valid) throw std::runtime_error(message);
}

} // namespace

int main() try {
    using namespace sim;
    for (double gap : {0., 4., 9.99}) {
        Simulation world(pair_scene(gap, 0));
        world.step(constants::fixed_time_step, {});
        const auto& a = *world.find_spacecraft(4);
        const auto& b = *world.find_spacecraft(5);
        check((b.body.position - a.body.position).length() >= 9.99999, "stationary hulls overlap");
        check(a.hit_points == 100 && b.hit_points == 100, "damage at rest");
    }
    for (double speed : {1., 1400.}) {
        Simulation world(pair_scene(10.01, speed));
        world.step(constants::fixed_time_step, {});
        const auto& a = *world.find_spacecraft(4);
        const auto& b = *world.find_spacecraft(5);
        check(b.body.position.x - a.body.position.x >= 9.99999, "hulls crossed");
        check(b.body.velocity.x > a.body.velocity.x, "missing impulse");
        check(std::abs(a.body.velocity.x + b.body.velocity.x) < 1e-5, "lost linear momentum");
    }
    {
        auto scene = pair_scene(12, 150, 2);
        Simulation world(scene);
        Simulation replay(std::move(scene));
        world.step(constants::fixed_time_step, {});
        replay.step(constants::fixed_time_step, {});
        const auto& a = *world.find_spacecraft(4);
        const auto& b = *world.find_spacecraft(5);
        check(a.body.angular_velocity * b.body.angular_velocity < 0, "missing off-axis response");
        check(a.hit_points < 100 && b.hit_points < 100, "impact did not damage both hulls");
        check(a.body.angular_velocity == replay.find_spacecraft(4)->body.angular_velocity,
              "contact changed across identical runs");
    }
    {
        auto scene = pair_scene(0, 0);
        auto& systems = scene.universe.galaxies.front().star_systems;
        auto remote = systems.front();
        remote.id = 6;
        remote.celestial_bodies.front().id = 7;
        systems.push_back(remote);
        scene.models.back().system = 6;
        Simulation world(std::move(scene));
        world.step(constants::fixed_time_step, {});
        check((world.find_spacecraft(4)->body.position - world.find_spacecraft(5)->body.position)
              .length_squared() == 0, "cross-system phantom contact");
    }
    {
        auto scene = pair_scene(10.01, 1400);
        scene.models.back().position.y = 10.02;
        for (auto& ship : scene.models) ship.velocity.y = 250000;
        Simulation world(std::move(scene));
        world.step(constants::fixed_time_step, {});
        check(world.find_spacecraft(4)->body.velocity.x > 1399, "broad-phase false positive");
    }
    {
        auto scene = pair_scene(10.01, 1400);
        for (auto& ship : scene.models) ship.velocity.y = 250000;
        Simulation world(std::move(scene));
        world.step(constants::fixed_time_step, {});
        check(world.find_spacecraft(4)->body.velocity.x < 0, "orbital drift hid crossing");
    }
    {
        auto scene = pair_scene(6, 0);
        auto third = scene.models.back();
        third.id = 6;
        third.position.x += 6;
        scene.models.push_back(third);
        Simulation world(std::move(scene));
        world.step(constants::fixed_time_step, {});
        for (unsigned id : {4U, 5U}) {
            const auto left = world.find_spacecraft(id)->body.position;
            const auto right = world.find_spacecraft(id + 1)->body.position;
            check((right - left).length() >= 9.99999, "contact chain remained compressed");
        }
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
