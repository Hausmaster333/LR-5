#include "model_fixture.hpp"
#include <scenarios/frontier_models.hpp>
#include <scenarios/generated_session.hpp>
#include "world_geometry_fixture.hpp"
#include <sim/agents/agent_simulation.hpp>
#include <app/application.hpp>
#include <worldgen/world.hpp>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
static void check(bool result, const char *message) {
    if (!result)
        throw std::runtime_error(message);
}
struct ApplicationTransitTest {
    static void generated(const char* installed) {
        auto session = scenarios::generated_session(123);
        Application sample(installed, *session);
        sample.window.setVisible(false);
        const auto deferred = sample.simulation_state.deferred_system_count();
        sample.handle_key(sf::Keyboard::V);
        sample.handle_key(sf::Keyboard::F2);
        sample.handle_key(sf::Keyboard::F7);
        sample.draw_frame();
        check(deferred && deferred == sample.simulation_state.deferred_system_count(), "atlas keeps dormant systems");
        sample.handle_key(sf::Keyboard::P);
        check(sample.paused && !sample.navigation.search_open, "strategy owns input");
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
        {
            const auto& home = sample.game.outposts().front();
            const auto* station = world.find_station(home.station);
            const auto* beacon = world.find_beacon(home.beacon);
            check(station && beacon && home.depot != home.beacon, "port objects are independent");
            const auto camera = sample.camera;
            sample.camera.zoom = .06;
            sample.camera.position = (beacon->body.position + station->structural_origin()) * .5;
            const auto offset = sample.world_to_screen(beacon->body.position) -
                sample.world_to_screen(station->structural_origin());
            check(std::hypot(offset.x, offset.y) > 290, "separate local port positions");
            frame("nexus_port.png");
            sample.camera = camera;
        }
        bool saw_burn = false;
        bool saw_forward = false;
        for (int i = 0; i < 4200; ++i) {
            sample.game.step();
            if (saw_forward || i % 4) continue;
            for (const auto& actor : world.spacecrafts()) {
                if (actor.id == pilot || actor.assisted_throttle.length() <= 0 ||
                    !actor.physically_present() || !actor.alive() || actor.docked()) continue;
                const bool forward = sim::rotated(actor.assisted_throttle.normalized(), -actor.body.angle).x > 0.7;
                if (saw_burn && !forward) continue;
                sample.handle_key(sf::Keyboard::F6);
                sample.observed_object = actor.id;
                sample.update_observer_camera();
                const auto zoom = sample.camera.zoom;
                sample.camera.zoom = 8;
                sf::Texture pixels;
                const auto size = sample.window.getSize();
                check(pixels.create(size.x, size.y), "engine capture texture");
                sample.window.clear(sf::Color::Black);
                sample.draw_engine_effects(actor, true);
                pixels.update(sample.window);
                const auto image = pixels.copyToImage();
                const auto center = sample.world_to_screen(actor.structural_origin());
                const auto force = actor.assisted_throttle;
                unsigned lit = 0;
                for (unsigned y = 0; y < size.y; ++y) {
                    for (unsigned x = 0; x < size.x; ++x) {
                        if (image.getPixel(x, y) == sf::Color::Black) continue;
                        const auto along = (x - center.x) * force.x - (y - center.y) * force.y;
                        check(along < 0, "AI exhaust must face away from actual thrust");
                        ++lit;
                    }
                }
                check(lit > 20, "thrust with no visible plume");
                frame(forward ? "observer_thrust.png" : "observer_steering.png");
                saw_forward = forward;
                sample.camera.zoom = zoom;
                sample.handle_key(sf::Keyboard::Home);
                saw_burn = true;
                break;
            }
        }
        check(saw_burn, "expected civilian maneuver in the generated session");
        check(pilot && sample.game.stats().active_orders, "generated session in progress");
        sample.update_camera(0.016);
        check(sample.font_loaded && sample.hull_loaded && sample.station_loaded &&
              sample.standard_missile_loaded && sample.homing_missile_loaded, "runtime resources");
        check(sample.has_artwork(pilot), "artwork binding");
        frame("nexus_pilot.png");
        sample.handle_key(sf::Keyboard::H);
        frame("nexus_help.png");
        sample.handle_key(sf::Keyboard::H);
        sample.handle_key(sf::Keyboard::F1);
        frame("nexus_diagnostics.png");
        sample.handle_key(sf::Keyboard::F1);
        sample.handle_key(sf::Keyboard::F6);
        frame("nexus_observer.png");
        check(sample.observed_object && *sample.observed_object != pilot, "spectate a civilian");
        check(sample.observer_panel.width > 0 && sample.agent_panel.width > 0 &&
              !sample.observer_panel.intersects(sample.agent_panel), "separate observer panels");
        sf::Texture bar;
        const auto size = sample.window.getSize();
        check(bar.create(size.x, size.y), "observer header capture");
        sample.window.clear(sf::Color::Black);
        sample.draw_session_bar();
        bar.update(sample.window);
        check(bar.copyToImage().getPixel(size.x / 2, size.y - 56) == sf::Color::Black,
              "observation has no global stats strip");
        const auto original_ship = sample.observed_object;
        std::optional<std::uint32_t> transit;
        double nearest_midpoint = 1.0;
        bool local = false;
        for (const auto& actor : world.spacecrafts()) {
            const auto view = sample.game.civilians().activity(actor.id);
            if (!view || view->complete || view->steps.empty() || !view->goal_beacon || view->log.empty()) continue;
            const bool remote = actor.warp_drive.execution.state == sim::WarpState::Transit;
            if (remote) {
                const auto distance = std::abs(actor.warp_drive.transit_progress_at(world.tick()) - 0.5);
                if (distance < nearest_midpoint) {
                    nearest_midpoint = distance;
                    transit = actor.id;
                }
            } else if (!local) {
                sample.observed_object = actor.id;
                sample.update_observer_camera();
                frame("observer_local.png");
                local = true;
            }
        }
        check(transit && local, "local and travelling agents with a goal, plan and action history");
        sample.observed_object = transit;
        frame("observer_transit.png");
        sample.observed_object = pilot;
        sample.update_observer_camera();
        frame("observer_pilot.png");
        bool idle_seen = false;
        for (const auto& vessel : sample.simulation_state.spacecrafts()) {
            const auto view = sample.game.civilians().activity(vessel.id);
            if (!view || !view->idle || !sample.game.civilians().can_dispatch(vessel.id)) continue;
            idle_seen = true;
            const auto prior = sample.observed_object;
            sample.observed_object = vessel.id;
            sample.update_observer_camera();
            frame("observer_idle.png");
            sample.observed_object = prior;
            sample.update_observer_camera();
            break;
        }
        check(idle_seen, "a permanent crew can be observed before dispatch");
        for (const auto& vessel : world.spacecrafts()) {
            if (!vessel.cargo_lots) continue;
            sample.observed_object = vessel.id;
            sample.update_observer_camera();
            frame("observer_cargo.png");
            break;
        }
        sample.observed_object = original_ship;
        sample.handle_key(sf::Keyboard::J);
        check(sample.observed_object == original_ship, "J cannot cycle ships");
        sample.handle_key(sf::Keyboard::Tab);
        auto& roster = sample.roster;
        frame("observer_roster.png");
        check(roster.open && roster.rows.size() > roster.capacity && sample.observed_object == original_ship,
              "Tab opens working agents without switching the observed ship");
        for (const auto& row : roster.rows) {
            const auto view = sample.game.civilians().activity(row.id);
            check(view && view->owner == agents::Controller::Agent &&
                  (!view->idle || view->maintenance || row.transit || row.alert), "roster eligibility");
        }
        const auto click = [&](sf::FloatRect box) {
            sample.handle_observer_click({static_cast<int>(box.left + box.width / 2),
                                          static_cast<int>(box.top + box.height / 2)});
        };
        sample.handle_key(sf::Keyboard::PageDown);
        check(roster.first > 0, "page through agents");
        sample.handle_key(sf::Keyboard::P);
        check(!sample.paused, "search does not pause simulation");
        click(roster.filters[2]);
        frame("observer_transit_list.png");
        check(!roster.rows.empty(), "transit filter");
        for (const auto& row : roster.rows)
            check(row.transit && row.location.find("→") != std::string::npos, "transit endpoints");
        const auto search = [&](const std::string& value) {
            for (auto code : Application::utf8(value)) sample.handle_roster_text(code);
            sample.draw_frame();
        };
        search("тРаНзИт");
        check(!roster.rows.empty(), "case-insensitive Cyrillic search");
        search("zzzz");
        check(roster.rows.empty(), "empty search result");
        sample.handle_key(sf::Keyboard::Enter);
        check(roster.open && sample.observed_object == original_ship, "empty result cannot change camera");
        click(roster.clear);
        sample.draw_frame();
        const auto destination_id = roster.rows.front().id;
        sample.handle_key(sf::Keyboard::Enter);
        check(!roster.open && sample.observed_object == destination_id, "keyboard selects transit");
        sample.handle_key(sf::Keyboard::Tab);
        sample.draw_frame();
        click(roster.filters[1]);
        sample.draw_frame();
        check(roster.rows.size() == roster.total && roster.total == 999, "all AI agents");
        const auto local_ship = std::ranges::find_if(roster.rows, [](const auto& row) { return !row.transit; });
        check(local_ship != roster.rows.end(), "local selection candidate");
        const auto chosen = local_ship->id;
        search("№" + std::to_string(chosen));
        check(!roster.rows.empty() && roster.rows.front().id == chosen, "ship number lookup");
        const auto list = roster.list;
        click({list.left, list.top, list.width, list.height / roster.capacity});
        const auto& selected = *world.find_spacecraft(chosen);
        check(!roster.open && sample.observed_object == chosen && sample.camera.viewed_system_id == selected.current_system_id &&
              (sample.camera.position - selected.body.position).length() == 0, "row click follows local agent");
        sample.handle_key(sf::Keyboard::Tab);
        sample.handle_key(sf::Keyboard::Escape);
        check(!roster.open && sample.observer_mode == Application::ObserverMode::Sandbox &&
              sample.observed_object == chosen, "Escape only dismisses list");
        sample.handle_key(sf::Keyboard::Tab);
        sample.handle_key(sf::Keyboard::F7);
        check(!roster.open, "mode switch closes agent list");
        frame("nexus_strategy.png");
        sample.handle_key(sf::Keyboard::F9);
        sample.handle_key(sf::Keyboard::T);
        const auto initial_storms = world.storms().size();
        const auto* region = sample.strategic_galaxy();
        check(region && !region->star_systems.empty(), "galaxy visible");
        const auto anchor = sample.interstellar_to_screen(region->star_systems.front().interstellar_position_ly);
        sample.handle_observer_click(sf::Vector2i(anchor));
        check(world.storms().size() == initial_storms + 1, "manual front");
        frame("warp_front.png");
        sample.handle_key(sf::Keyboard::Delete);
        sample.handle_key(sf::Keyboard::B);
        sample.draw_frame();
        check(sample.weather_editor.corridors.size() == 2, "visible bridges");
        const auto point = sample.weather_editor.corridors.front().first;
        sample.handle_observer_click(sf::Vector2i(point));
        check(world.storms().size() == initial_storms + 1, "manual corridor blockade");
        frame("warp_bridge.png");
        sample.handle_observer_click(sf::Vector2i(sample.weather_editor.corridors.back().first));
        frame("warp_isolation.png");
        check(world.storms().size() == initial_storms + 2, "both bridges selected");
        sample.handle_key(sf::Keyboard::Delete);
        sample.handle_key(sf::Keyboard::Delete);
        sample.handle_key(sf::Keyboard::B);
        sample.handle_key(sf::Keyboard::F9);
        check(world.storms().size() == initial_storms, "undo storm");
        sample.draw_frame();
        const auto draft_ship = sample.strategy.ship;
        check(sample.strategy.inspector.width > 0, "system inspector");
        sample.handle_key(sf::Keyboard::Tab);
        frame("strategy_fleet.png");
        check(roster.open && !roster.rows.empty() && roster.filter == app::AgentRoster::Filter::Idle,
              "strategy lists available faction carriers");
        search("№" + std::to_string(*draft_ship));
        sample.handle_key(sf::Keyboard::Enter);
        check(!roster.open && sample.strategy.ship == draft_ship, "select carrier without changing pilot");
        click(sample.strategy.follow_ship);
        check(sample.observer_mode == Application::ObserverMode::Sandbox && sample.observed_object == draft_ship,
              "watch chosen strategy ship");
        sample.handle_key(sf::Keyboard::Tab);
        sample.draw_frame();
        click(roster.filters[6]);
        frame("observer_stations.png");
        check(roster.rows.size() == sample.game.outposts().size(), "station filter");
        const auto watched = roster.rows.at(0).id;
        sample.handle_key(sf::Keyboard::Enter);
        frame("observer_station.png");
        check(sample.observed_object == watched &&
              (sample.camera.position - world.find_station(watched)->structural_origin()).length() == 0 &&
              sample.observer_panel.width && sample.agent_panel.width, "physical station follow");
        sample.handle_key(sf::Keyboard::F7);
        sample.handle_key(sf::Keyboard::R);
        frame("strategy_orders.png");
        check(roster.open && !roster.rows.empty() && roster.filter == app::AgentRoster::Filter::Deliveries,
              "strategy can inspect active delivery routes");
        const auto route_ship = roster.rows[roster.cursor].id;
        sample.handle_key(sf::Keyboard::F6);
        check(sample.observed_object == route_ship && !roster.open, "watch highlighted flight");
        sample.handle_key(sf::Keyboard::F7);
        sample.handle_key(sf::Keyboard::B);
        frame("strategy_universe.png");
        const auto& other = world.atlas().back();
        const auto target = sample.interstellar_to_screen(other.universe_position_ly);
        sample.handle_observer_click({int(target.x), int(target.y)});
        check(sample.strategic_galaxy() == &other, "open second galaxy");
        frame("strategy_colony.png");
        const auto& port = sample.game.outposts().back();
        const auto screen = sample.interstellar_to_screen(world.map_system(port.system)->interstellar_position_ly);
        const auto select_store = [&] {
            sample.handle_observer_click({int(screen.x), int(screen.y)});
            sample.draw_frame();
            const auto stores = sample.system_depots();
            check(stores.size() > 1, "several stations in the colony");
            for (std::size_t i = 0; i < stores.size() && sample.inspected_depot() != port.depot; ++i) {
                click(sample.strategy.system_actions[5]);
                sample.draw_frame();
            }
        };
        select_store();
        frame("strategy_stations.png");
        check(sample.strategy.inspected_system == port.system && sample.inspected_depot() == port.depot,
              "inspect remote warehouse");
        click(sample.strategy.system_actions[3]);
        check(sample.observer_mode == Application::ObserverMode::Sandbox &&
              sample.observed_object == port.station && sample.camera.viewed_system_id == port.system,
              "jump directly to the selected colony");
        frame("observer_colony.png");
        sample.handle_key(sf::Keyboard::F7);
        sample.open_strategy_map(other.id);
        select_store();
        click(sample.strategy.system_actions[1]);
        check(sample.strategy.destination == port.depot && port.depot != port.beacon, "explicit warehouse recipient");
        sample.handle_key(sf::Keyboard::V);
        check(sample.strategic_map_level == Application::StrategicMapLevel::StarSystem, "inspect selected system");
        frame("strategy_local.png");
        check(sample.beacon_labels.size() > 1, "separate station targets in a compact system");
        for (const auto& a : sample.beacon_labels)
            for (const auto& b : sample.beacon_labels)
                if (&a != &b) check(!a.bounds.intersects(b.bounds), "station labels overlap");
        sample.handle_key(sf::Keyboard::V);
        check(sample.strategic_galaxy() == &other, "return to selected galaxy");
        sample.open_strategy_map();
        sample.handle_key(sf::Keyboard::RBracket);
        check(sample.strategy.amount == 2, "change load");
        sample.handle_key(sf::Keyboard::LBracket);
        check(sample.strategy.amount == 1, "decrease load");
        for (const auto& port : sample.game.outposts()) {
            if (world.map_galaxy_for_system(port.system) != sample.strategic_galaxy()) continue;
            const auto center = sample.interstellar_to_screen(world.map_system(port.system)->interstellar_position_ly);
            check(center.y > 60 && center.y < sample.strategy_panel_bounds().top - 51,
                  "strategy ports above orders panel");
        }
        check(sample.strategy.ship && sample.strategy.source && sample.strategy.destination,
              "generated strategy draft");
        click(sample.strategy.amount_buttons[1]);
        sample.handle_key(sf::Keyboard::Enter);
        sample.handle_key(sf::Keyboard::Enter);
        check(sample.selected_strategy_receipt() && sample.selected_strategy_receipt()->amount == 2 &&
              sample.selected_strategy_receipt()->destination == port.depot, "real intergalactic strategy request");
        sample.zoom_anchor = {640, 360};
        sample.camera.zoom_remaining = 0.4;
        const auto initial = sample.camera.zoom;
        sample.update_camera(0.016);
        sample.render();
        check(sample.camera.zoom > initial && sample.camera.zoom_remaining > 0, "smooth camera.zoom");
        sample.camera.zoom_remaining = -1.95;
        for (int i = 0; i < 10; ++i) {
            sample.visual_time += 0.016;
            sample.update_camera(0.016);
            sample.render();
        }
        check(sample.strategic_map_level == Application::StrategicMapLevel::Universe &&
              sample.chart_fade_until > sample.visual_time, "camera.zoom crosses scale with a blend");
        sample.handle_key(sf::Keyboard::Home);
        sample.render();
        check(world.tick() == 4200 && world.active_spacecraft_id_value() == pilot &&
            sample.observer_mode == Application::ObserverMode::Off, "no restart or pilot swap");
        sample.game.step();
        if (sample.selected_strategy_receipt()->status == sim::DeliveryStatus::Denied)
            throw std::runtime_error(sample.selected_strategy_receipt()->reason);
        check((sample.selected_strategy_receipt()->status == sim::DeliveryStatus::Reserved ||
               sample.selected_strategy_receipt()->status == sim::DeliveryStatus::InCargo),
              "strategy processed after returning to pilot");
        sample.handle_key(sf::Keyboard::F7);
        sample.open_strategy_map(other.id);
        select_store();
        sample.handle_key(sf::Keyboard::V);
        sample.draw_frame();
        const auto selected_label = std::ranges::find_if(sample.beacon_labels,
            [&](const auto& label) { return label.station == port.station; });
        check(selected_label != sample.beacon_labels.end(), "station has a selectable label");
        click(selected_label->bounds);
        check(sample.observer_mode == Application::ObserverMode::Sandbox &&
              sample.observed_object == port.station, "label click follows exact station");
        const auto initial_position = sample.camera.position;
        sample.game.step();
        sample.update_camera(0.016);
        check((sample.camera.position - initial_position).length() > 0 &&
              (sample.camera.position - world.find_station(port.station)->structural_origin()).length() == 0 &&
              world.active_spacecraft_id_value() == pilot, "station tracks orbit without pilot swap");
    }

    static void custom(const char* installed) {
        sim::UniversePlan plan;
        plan.galaxies = {{9, "Test", {}, {}, 0, 1}};
        sim::SettlementPlan settings;
        settings.pilot = true;
        settings.fleet = 1;
        settings.models = scenarios::frontier_models(8, false);
        auto catalog = settings.models.catalog->snapshot();
        settings.models.courier = catalog->publish(model_fixture::vessel(*catalog, 0));
        settings.models.catalog = catalog;
        sim::Frontier scene(plan, settings);
        Application sample(installed, scene);
        sample.window.setVisible(false);
        const auto& ship = scene.world().active_spacecraft();
        check(!sample.has_artwork(ship.id) && !ship.warp_available() && !ship.maximum_fuel_mass,
              "unclassified vessel inherited equipment or artwork");
        check(sample.ship_label(ship).find("Test vessel") != std::string::npos,
              "unclassified vessel lost its name");
        const auto& beacon = scene.world().active_star_system().navigation_beacons.front();
        check(sample.beacon_short_name(beacon.id) == beacon.name, "full data-driven beacon name");
        for (auto key : {sf::Keyboard::H, sf::Keyboard::H, sf::Keyboard::F1, sf::Keyboard::F1,
                         sf::Keyboard::Tab, sf::Keyboard::Home}) {
            sample.handle_key(key);
            sample.render();
        }
        check(!scene.world().tick() && sample.observer_mode == Application::ObserverMode::Off,
              "rendering changed the session");
    }

    static int run(int argc, char **argv) {
        check(argc == 2, "pass installed executable path");
        generated(argv[1]);
        custom(argv[1]);
        auto session = scenarios::generated_session(124);
        Application app(argv[1], *session);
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
            app.game.step();
        check(s.warp_drive.execution.state == sim::WarpState::Transit && s.warp_drive.transit_id(), "T21 real admission");
        const auto t = w.tick();
        const auto origin = s.body.position;
        app.handle_observer_key(sf::Keyboard::F6);
        app.observed_object.reset();
        app.camera.enter_free_mode();
        app.camera.viewed_system_id = refs[0].system_id;
        app.camera.position = origin;
        check(app.handle_observer_click({static_cast<int>(size.x / 2), static_cast<int>(size.y / 2)}) &&
                  !app.observed_object,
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
            app.game.step();
        app.camera.mode = CameraMode::FollowShip;
        const auto middle = w.tick();
        const auto pilot_frame = draw([&] { app.draw_frame(); });
        const auto tunnel = draw([&] { app.draw_transit(w.active_spacecraft()); });
        check(!same(blank, tunnel), "visible transit scene");
        const auto ready = app.tunnel_ready;
        app.tunnel_ready = false;
        check(!same(blank, draw([&] { app.draw_transit(w.active_spacecraft()); })), "shader-free transit scene");
        app.tunnel_ready = ready;
        if (std::getenv("NEXUS_CAPTURE_UI")) check(pilot_frame.saveToFile("warp_pilot.png"), "capture pilot");
        check(!same(blank, pilot_frame) &&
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
        app.observed_object = id;
        app.camera.viewed_system_id = refs[1].system_id;
        check(app.font_loaded && app.observer_mode == Application::ObserverMode::Sandbox, "T21 visible remote status");
        const auto observed = draw([&] { app.draw_frame(); });
        if (std::getenv("NEXUS_CAPTURE_UI")) check(observed.saveToFile("warp_observer.png"), "capture observer");
        check(same(observed, draw([&] { app.draw_frame(); })), "deterministic transit scene");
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
            app.game.step();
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
            app.game.step();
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
