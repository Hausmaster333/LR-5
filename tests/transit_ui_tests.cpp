#include "model_fixture.hpp"
#include <scenarios/generated_session.hpp>
#include "world_geometry_fixture.hpp"
#include <app/application.hpp>
#include <worldgen/world.hpp>
#include <cstring>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
static void check(bool result, const char *message) {
    if (!result)
        throw std::runtime_error(message);
}
struct ApplicationTransitTest {
    static sim::WorldDefinition second_profile() {
        sim::WorldDefinition world;
        sim::StarSystem system;
        system.id = 200;
        system.name = "neutral";
        sim::CelestialBody star;
        star.id = 201;
        star.mass = 1e24;
        star.radius = 1e5;
        star.type = sim::CelestialBodyType::Star;
        sim::CelestialBody moon;
        moon.id = 202;
        moon.name = "Pan";
        moon.mass = 1e19;
        moon.radius = 1e4;
        moon.parent_body_id = star.id;
        moon.orbit.semi_major_axis = 2e7;
        system.celestial_bodies = {moon, star};
        world.universe.galaxies.push_back({100, "neutral", {}, {system}});
        auto catalog = std::make_shared<sim::PrototypeCatalog>();
        world.catalog = catalog;
        const auto model = catalog->publish(model_fixture::vessel(*catalog, 0));
        world.models.push_back({model, 203, 200, {1e7, 0}, {}, 0, 0, {}});
        world.active_ship = 203;
        return world;
    }

    static void generated(const char* installed) {
        Application sample(installed, {}, ::scenarios::generated_session(123));
        sample.window.setVisible(false);
        const auto deferred = sample.simulation_state.deferred_system_count();
        sample.handle_key(sf::Keyboard::V);
        sample.handle_key(sf::Keyboard::F2);
        sample.handle_key(sf::Keyboard::F7);
        sample.draw_frame();
        check(deferred && deferred == sample.simulation_state.deferred_system_count(), "atlas keeps dormant systems");
        sample.handle_key(sf::Keyboard::P);
        check(sample.paused && !sample.navigation_search_open, "strategy owns input");
        sample.handle_key(sf::Keyboard::P);
        sample.handle_key(sf::Keyboard::Home);
        const auto frame = [&](const char* path) {
            sample.draw_frame();
            if (std::getenv("NEXUS_CAPTURE_UI")) {
                sf::Texture capture;
                const auto size = sample.window.getSize();
                check(capture.create(size.x, size.y), "capture texture");
                capture.update(sample.window);
                check(capture.copyToImage().saveToFile(path), "save frame");
            }
            sample.window.display();
        };
        auto& world = sample.simulation_state;
        const auto pilot = world.active_spacecraft_id_value();
        for (int i = 0; i < 4200; ++i) sample.game.frontier()->step();
        check(pilot && sample.game.frontier()->stats().active_orders, "generated session in progress");
        sample.update_camera(0.016);
        frame("nexus_pilot.png");
        sample.handle_key(sf::Keyboard::F6);
        frame("nexus_observer.png");
        check(sample.observed_ship && *sample.observed_ship != pilot, "spectate a civilian");
        sample.handle_key(sf::Keyboard::J);
        check(sample.observed_ship && !sample.game.agents()->complete(*sample.observed_ship) &&
              sample.game.agents()->inspect(*sample.observed_ship), "select a working agent");
        sample.handle_key(sf::Keyboard::F7);
        frame("nexus_strategy.png");
        for (const auto& port : sample.game.frontier()->outposts()) {
            const auto center = sample.interstellar_to_screen(world.find_star_system(port.system)->interstellar_position_ly);
            check(center.y > 60 && center.y < sample.strategy_panel_bounds().top - 51,
                  "strategy ports above orders panel");
        }
        check(sample.strategy_ship && sample.strategy_source && sample.strategy_destination,
              "generated strategy draft");
        sample.handle_key(sf::Keyboard::Enter);
        sample.handle_key(sf::Keyboard::Enter);
        check(sample.selected_strategy_receipt() != nullptr, "real strategy request");
        sample.zoom_anchor = {640, 360};
        sample.zoom_remaining = 0.4;
        const auto initial = sample.zoom;
        sample.update_camera(0.016);
        sample.render();
        check(sample.zoom > initial && sample.zoom_remaining > 0, "smooth zoom");
        sample.zoom_remaining = -1.95;
        for (int i = 0; i < 10; ++i) {
            sample.visual_time += 0.016;
            sample.update_camera(0.016);
            sample.render();
        }
        check(sample.strategic_map_level == Application::StrategicMapLevel::Universe &&
              sample.chart_fade_until > sample.visual_time, "zoom crosses scale with a blend");
        sample.handle_key(sf::Keyboard::Home);
        sample.render();
        check(world.tick() == 4200 && world.active_spacecraft_id_value() == pilot &&
            sample.observer_mode == Application::ObserverMode::Off, "no restart or pilot swap");
        sample.game.frontier()->step();
        check((sample.selected_strategy_receipt()->status == sim::DeliveryStatus::Reserved ||
               sample.selected_strategy_receipt()->status == sim::DeliveryStatus::InCargo),
              "strategy processed after returning to pilot");
    }

    static void neutral(const char* installed) {
        ::app::PresentationProfile profile;
        profile.build_world = second_profile;
        Application sample(installed, std::move(profile));
        auto& world = sample.simulation_state;
        const auto& pilot = world.active_spacecraft();
        check(!pilot.warp_available() && pilot.maximum_fuel_mass == 0 && !pilot.weapons_control,
              "neutral HUD must support a pilot without weapons, tanks or warp");
        const auto initial = world.session_generation();
        world.step(sim::constants::fixed_time_step,{});
        const auto g = world.gravity_contribution_at(200, 202, {1e7,0});
        sample.handle_key(sf::Keyboard::G);
        check(g && world.gravity_contribution_at(200, 202, {1e7,0})->x == g->x,
            "A30 no implicit G target outside LR-5");
        sample.render();
        sample.open_system_map(200);
        sample.render();
        check(world.tick() == 1, "A30 HUD and map are not a simulation step");
        sample.handle_key(sf::Keyboard::R);
        check(world.session_generation() == initial, "A30 the map still guards restart");
        sample.handle_key(sf::Keyboard::Home);
        sample.handle_key(sf::Keyboard::R);
        check(world.session_generation() == initial + 1 && world.tick() == 0 &&
            world.active_star_system_id_value() == 200 && world.active_spacecraft_id_value() == 203 &&
            world.stations().empty(), "A30 native restart retains a neutral profile");
        sample.handle_key(sf::Keyboard::N);
        check(world.session_generation() == initial + 2 && world.active_spacecraft_id_value() == 203,
            "A30 new seed retains the same profile boundary");
    }

    static void presentation_reset(const char* installed) {
        ::app::PresentationProfile profile;
        unsigned build = 0;
        profile.build_world = [&build] {
            auto world = second_profile();
            sim::NavigationBeacon beacon;
            beacon.id = 204;
            beacon.parent_body_id = 201;
            beacon.orbit.semi_major_axis = 3.0e7;
            beacon.name = build++ == 0 ? "Initial: displayed" : "Reloaded: displayed";
            world.universe.galaxies.front().star_systems.front().navigation_beacons.push_back(beacon);
            beacon.id = 205;
            beacon.name = "No generated style";
            world.universe.galaxies.front().star_systems.front().navigation_beacons.push_back(beacon);
            return world;
        };
        profile.initial_beacon_label = [](const auto& beacon) { return '[' + beacon.name + ']'; };
        profile.beacon_labels.emplace(205, "Explicit: preserved");
        Application sample(installed, std::move(profile));
        check(sample.beacon_short_name(204) == "[Initial: displayed]" &&
            sample.beacon_short_name(205) == "Explicit: preserved", "W09 initial and explicit labels");
        sample.handle_key(sf::Keyboard::R);
        check(sample.beacon_short_name(204) == "[Reloaded: displayed]" &&
            sample.beacon_short_name(205) == "Explicit: preserved", "W09 restart regenerates derived labels only");
        worldgen::World catalog;
        catalog.systems = {{{1, {0, 0}}, 1, "Foreign: full", false}};
        const auto added = sample.simulation_state.install_generated_region(catalog);
        const auto* beacon = sample.simulation_state.find_beacon(added.front().beacon_id);
        check(beacon && sample.beacon_short_name(beacon->id) == beacon->name &&
            beacon->name.find(':') != std::string::npos, "W09 foreign colon is not rewritten");
        std::cout << "W09 PASS rebuild captions at reset and keep new region labels verbatim\n";
    }

    static int run(int argc, char **argv) {
        check(argc == 2, "pass installed executable path");
        generated(argv[1]);
        neutral(argv[1]);
        presentation_reset(argv[1]);
        Application app(argv[1], ::app::lr5_presentation());
        auto &w = app.simulation_state;
        sim::WorldGeometryFixture::clear_asteroids(w);
        worldgen::World cat;
        cat.systems = {{{1, {0, 0}}, 1, "UI A", false}, {{2, {5, 0}}, 1, "UI B", false}};
        cat.connections = {{1, 2, 25, true}};
        const auto refs = w.install_generated_region(cat);
        auto &s = sim::WorldGeometryFixture::active_ship_for_setup(w);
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
        for (unsigned i = 0; i < 2000 && !s.warp_drive.transit_id(); ++i)
            w.step(sim::constants::fixed_time_step, {});
        check(s.warp_drive.execution.state == sim::WarpState::Transit && s.warp_drive.transit_id(), "T21 real admission");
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
        const auto absent = draw([&] { app.draw_system_map(); });
        // Меняем только пространственное присутствие, чтобы проверить именно маркер корабля.
        const auto transit = std::get<sim::InTransit>(s.location.value);
        s.location.value = sim::InSystem{refs[0].system_id};
        const auto present = draw([&] { app.draw_system_map(); });
        s.location.value = transit;
        check(!same(absent, present), "T21 live map excludes transit marker but draws physical marker");
        app.handle_observer_key(sf::Keyboard::Home);
        check(app.observer_mode == Application::ObserverMode::Off, "T21 real pilot mode switch");
        const auto half = s.warp_drive.execution.transit_ticks / 2;
        for (unsigned i = 0; i < half; ++i)
            w.step(sim::constants::fixed_time_step, {});
        app.camera.mode = CameraMode::FollowShip;
        const auto middle = w.tick();
        check(!same(blank, draw([&] { app.draw_warp_effects(); })) &&
                  s.warp_drive.transit_progress_at(middle) == static_cast<double>(half) / s.warp_drive.execution.transit_ticks,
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
        const auto &star = w.find_star_system(refs[1].system_id)->celestial_bodies.front();
        const auto prior_radius = star.radius;
        sim::WorldGeometryFixture::set_body_radius(w, refs[1].system_id, star.id,
            (destination->body.position - star.body.position).length() + destination->activation_radius + destination->safe_exit_radius + 1000);
        // Вся область альтернативных выходов перекрыта до расчётной границы.
        const auto due = s.warp_drive.execution.admitted_tick + s.warp_drive.execution.transit_ticks;
        check(due > middle && due - middle <= s.warp_drive.execution.transit_ticks, "valid exit boundary");
        while (w.tick() < due)
            w.step(sim::constants::fixed_time_step, {});
        const auto observer_wait = draw([&] { app.draw_observer_ui(); });
        check(s.warp_drive.transit_progress_at(w.tick()) == 1.0, "T21 waiting exit reaches exactly 100 percent");
        check(s.warp_drive.execution.issue == sim::WarpIssue::WaitingExit && !s.physically_present() &&
                  !same(observer_wait, observer_transit) && app.camera.viewed_system_id != s.current_system_id,
              "T21 actual remote Sandbox WaitingExit status differs from transit progress");
        check(same(blank, draw([&] { app.draw_spacecrafts(); })) &&
                  same(blank, draw([&] { app.draw_debug_entity_colliders(); })),
              "T21 blocked exit remains empty of hull and collider");
        sim::WorldGeometryFixture::set_body_radius(w, refs[1].system_id, star.id, prior_radius);
        app.handle_observer_key(sf::Keyboard::Home);
        for (unsigned i = 0; i < 2000 && !s.physically_present(); ++i)
            w.step(sim::constants::fixed_time_step, {});
        check(s.current_system_id == refs[1].system_id && s.warp_drive.execution.current_route_index == 1,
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
