#include <app/Application.hpp>
#include <worldgen/world.hpp>
#include <cstring>
#include <iostream>
#include <stdexcept>
static void check(bool result, const char *message) {
    if (!result)
        throw std::runtime_error(message);
}
struct ApplicationTransitTest {
    static int run(int argc, char **argv) {
        check(argc == 2, "pass installed executable path");
        Application app(argv[1]);
        auto &w = app.simulation_state;
        w.asteroids().clear();
        worldgen::World cat;
        cat.systems = {{{1, {0, 0}}, 1, "UI A", false}, {{2, {5, 0}}, 1, "UI B", false}};
        cat.connections = {{1, 2, 25, true}};
        const auto refs = w.install_generated_region(cat);
        auto &s = w.active_spacecraft();
        const auto id = s.id;
        if (s.docked())
            w.try_toggle_docking();
        const auto *start = w.find_beacon(refs[0].beacon_id);
        s.current_system_id = refs[0].system_id;
        s.body.position = s.previous_position = start->body.position;
        s.body.velocity = start->body.velocity;
        w.active_star_system_id = refs[0].system_id;
        const auto route = w.preview_known_routes_for_ship(id, refs[0].beacon_id, refs[1].beacon_id, w.route_graph(),
                                                           {s.fuel_mass, s.warp_energy_j});
        check(route.success && s.physically_present(), "T21 physical pre-admission ship");
        const auto size = app.window.getSize();
        sf::Texture sample;
        check(sample.create(size.x, size.y), "SFML framebuffer");
        auto draw = [&](auto render) {
            app.window.clear(sf::Color::Black);
            render();
            sample.update(app.window);
            app.window.display();
            return sample.copyToImage();
        };
        auto same = [&](const sf::Image &a, const sf::Image &b) {
            return std::memcmp(a.getPixelsPtr(), b.getPixelsPtr(), size.x * size.y * 4) == 0;
        };
        const auto blank = draw([] {});
        app.camera.viewed_system_id = refs[0].system_id;
        app.camera.position = s.body.position;
        check(!same(blank, draw([&] { app.draw_spacecrafts(); })) &&
                  !same(blank, draw([&] { app.draw_debug_entity_colliders(); })),
              "T21 actual pre-admission hull and collider");
        check(w.start_warp_route_for_ship(id, route.routes.front()).success, "T21 real route");
        for (unsigned i = 0; i < 2000 && !s.warp_drive.transit_id; ++i)
            w.step(sim::constants::fixed_time_step, {});
        check(s.warp_drive.state == sim::WarpState::Transit && s.warp_drive.transit_id, "T21 real admission");
        const auto t = w.tick();
        const auto origin = s.body.position;
        app.handle_observer_key(sf::Keyboard::F6);
        app.observed_ship.reset();
        app.camera.enter_free_mode();
        app.camera.viewed_system_id = refs[0].system_id;
        app.camera.position = origin;
        check(app.handle_observer_click({static_cast<int>(size.x / 2), static_cast<int>(size.y / 2)}) &&
                  !app.observed_ship,
              "T21 actual Sandbox click rejects missing hull");
        check(same(blank, draw([&] { app.draw_spacecrafts(); })) &&
                  same(blank, draw([&] { app.draw_debug_entity_colliders(); })),
              "T21 actual hull/collider frames empty");
        app.open_system_map(refs[0].system_id);
        const auto absent = draw([&] { app.draw_solar_system_map(); });
        // Позитивный контроль чувствительности пикселей: между кадрами физика не запускается.
        s.warp_drive.state = sim::WarpState::Idle;
        const auto present = draw([&] { app.draw_solar_system_map(); });
        s.warp_drive.state = sim::WarpState::Transit;
        check(!same(absent, present), "T21 live map excludes transit marker but draws physical marker");
        app.handle_observer_key(sf::Keyboard::Home);
        check(app.observer_mode == Application::ObserverMode::Off, "T21 real pilot mode switch");
        const auto half = s.warp_drive.transit_ticks / 2;
        for (unsigned i = 0; i < half; ++i)
            w.step(sim::constants::fixed_time_step, {});
        app.camera.mode = CameraMode::FollowShip;
        const auto middle = w.tick();
        check(!same(blank, draw([&] { app.draw_warp_effects(); })) &&
                  s.warp_drive.transit_progress_at(middle) == static_cast<double>(half) / s.warp_drive.transit_ticks,
              "T21 actual pilot transit progress is visibly drawn");
        app.handle_key(sf::Keyboard::P);
        check(app.paused, "T21 actual pause handler");
        app.camera.viewed_system_id = refs[1].system_id;
        app.camera.position = w.find_beacon(refs[1].beacon_id)->body.position;
        app.render();
        app.render();
        check(w.tick() == middle && middle > t && !s.physically_present(),
              "T21 camera change and paused draw do not progress clock/world");
        app.handle_key(sf::Keyboard::P);
        check(!app.paused, "T21 resume");
        app.handle_observer_key(sf::Keyboard::F6);
        app.observed_ship = id;
        app.camera.viewed_system_id = refs[1].system_id;
        check(app.font_loaded && app.observer_mode == Application::ObserverMode::Sandbox, "T21 visible remote status");
        const auto observer_transit = draw([&] { app.draw_observer_ui(); });
        // Блокировка настоящей точки выхода через существующий небесный коллайдер,
        // как в проверяемой сцене T19; OrbitModel и координаты маяка не меняются.
        const auto *destination = w.find_beacon(refs[1].beacon_id);
        auto &star = const_cast<sim::CelestialBody &>(w.find_star_system(refs[1].system_id)->celestial_bodies.front());
        const auto prior_radius = star.radius;
        star.radius = (destination->body.position - star.body.position).length() + destination->safe_exit_radius + 1000;
        for (unsigned i = 0; i < 2000 && s.warp_drive.issue != sim::WarpIssue::WaitingExit; ++i)
            w.step(sim::constants::fixed_time_step, {});
        const auto observer_wait = draw([&] { app.draw_observer_ui(); });
        check(s.warp_drive.transit_progress_at(w.tick()) == 1.0, "T21 waiting exit reaches exactly 100 percent");
        check(s.warp_drive.issue == sim::WarpIssue::WaitingExit && !s.physically_present() &&
                  !same(observer_wait, observer_transit) && app.camera.viewed_system_id != s.current_system_id,
              "T21 actual remote Sandbox WaitingExit status differs from transit progress");
        check(same(blank, draw([&] { app.draw_spacecrafts(); })) &&
                  same(blank, draw([&] { app.draw_debug_entity_colliders(); })),
              "T21 blocked exit remains empty of hull and collider");
        star.radius = prior_radius;
        app.handle_observer_key(sf::Keyboard::Home);
        for (unsigned i = 0; i < 2000 && !s.physically_present(); ++i)
            w.step(sim::constants::fixed_time_step, {});
        check(s.current_system_id == refs[1].system_id && s.warp_drive.current_route_index == 1,
              "T21 only destination arrival");
        app.camera.viewed_system_id = s.current_system_id;
        app.camera.position = s.body.position;
        check(!same(blank, draw([&] { app.draw_spacecrafts(); })) &&
                  !same(blank, draw([&] { app.draw_debug_entity_colliders(); })),
              "T21 actual destination hull/collider restored");
        std::cout << "T21 PASS SFML framebuffer and actual Sandbox selection, map marker, pilot progress, remote "
                     "WaitingExit, pause, camera and destination hull\n";
        return 0;
    }
};
int main(int argc, char **argv) { return ApplicationTransitTest::run(argc, argv); }
