#include "model_fixture.hpp"
#include "graph_test_support.hpp"

#include <sim/simulation.hpp>

#include <cstddef>
#include <cstdlib>
#include <new>

namespace {

std::ptrdiff_t allocations_before_failure = -1;

sim::WorldDefinition armed_world() {
    sim::WorldDefinition profile;
    sim::Galaxy galaxy;
    galaxy.id = 1;
    sim::StarSystem system;
    system.id = 2;
    sim::CelestialBody star;
    star.id = 3;
    star.type = sim::CelestialBodyType::Star;
    star.mass = 1e17;
    star.radius = 1e3;
    system.celestial_bodies.push_back(star);
    galaxy.star_systems.push_back(system);
    profile.universe.galaxies.push_back(galaxy);
    auto catalog = std::make_shared<sim::PrototypeCatalog>();
    profile.catalog = catalog;
    auto ship = model_fixture::vessel(*catalog);
    const auto gun = model_fixture::turret(*catalog);
    ship.mount("gun", gun);
    ship.mount("second", gun);
    profile.active_ship = 30;
    profile.models.push_back({model_fixture::armed(*catalog, std::move(ship), 4), 30, 2, {1e7, 0}, {}, 0, 0, {}});
    sim::Asteroid rock;
    rock.id = 31;
    rock.current_system_id = 2;
    rock.motion = sim::AsteroidMotion::Inertial;
    rock.radius = 2;
    rock.body.position = rock.previous_position = {1e7 + 1000, 10};
    profile.asteroids.push_back(rock);
    return profile;
}

bool same_aim(const sim::GunTurret& left, const sim::GunTurret& right) {
    return left.local_angle == right.local_angle &&
        left.desired_local_angle == right.desired_local_angle &&
        left.aim_error == right.aim_error &&
        left.has_firing_solution == right.has_firing_solution &&
        left.reload_timer == right.reload_timer &&
        left.muzzle_flash_timer == right.muzzle_flash_timer;
}

} // namespace

// Подмена выделения действует только в процессе этой проверки.
void* operator new(std::size_t size) {
    if (allocations_before_failure == 0) {
        allocations_before_failure = -1;
        throw std::bad_alloc();
    }
    if (allocations_before_failure > 0) --allocations_before_failure;
    if (void* memory = std::malloc(size > 0 ? size : 1)) return memory;
    throw std::bad_alloc();
}

void operator delete(void* memory) noexcept { std::free(memory); }
void operator delete(void* memory, std::size_t) noexcept { std::free(memory); }

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        sim::Simulation baseline(armed_world());
        expect(baseline.select_target(31).status == sim::TargetSelectionStatus::Acquired,
            "railgun target selected");
        const auto& initial = baseline.active_spacecraft();
        sim::Simulation control(baseline);
        const auto shot = control.try_fire(sim::WeaponType::Railgun);
        expect(shot.success && shot.projectile_id == 32, "control projectile reserves the next ID");

        // Повторяем с одинаковыми ёмкостями пулов, включая сбои после создания части компонентов.
        for (std::ptrdiff_t index = 0; ; ++index) {
            sim::Simulation world(baseline);
            allocations_before_failure = index;
            bool refused = false;
            bool fired = false;
            try {
                fired = world.try_fire(sim::WeaponType::Railgun).success;
            } catch (const std::bad_alloc&) {
                refused = true;
            }
            allocations_before_failure = -1;
            if (!refused) {
                expect(index > 0 && fired, "fault sweep reaches a successful shot after allocation failures");
                break;
            }

            const auto& ship = world.active_spacecraft();
            expect(world.projectiles().empty(), "no partial projectile is visible");
            expect(ship.selected_target == initial.selected_target &&
                ship.next_turret == initial.next_turret && ship.railgun_ammo == initial.railgun_ammo &&
                ship.body.mass == initial.body.mass && ship.body.inertia == initial.body.inertia &&
                (ship.body.velocity - initial.body.velocity).length() == 0.0 &&
                ship.body.angular_velocity == initial.body.angular_velocity &&
                ship.weapon_cooldown == initial.weapon_cooldown &&
                same_aim(ship.turrets[0], initial.turrets[0]) &&
                same_aim(ship.turrets[1], initial.turrets[1]) && world.consume_events().empty(),
                "failed shot preserves aim, ammunition, recoil, timers and effects");

            const auto retry = world.try_fire(sim::WeaponType::Railgun);
            const auto& expected = control.active_spacecraft();
            expect(retry.success && retry.projectile_id == shot.projectile_id &&
                ship.railgun_ammo == expected.railgun_ammo && ship.next_turret == expected.next_turret &&
                ship.body.mass == ship.total_mass() && ship.body.inertia == ship.moment_of_inertia() &&
                (ship.body.velocity - expected.body.velocity).length() == 0.0 &&
                ship.body.angular_velocity == expected.body.angular_velocity &&
                same_aim(ship.turrets[0], expected.turrets[0]) &&
                same_aim(ship.turrets[1], expected.turrets[1]),
                "retry uses the same ID and publishes the same shot");
        }
    });
}
