#include "app/Application.hpp"
#include <sim/fixed_step_driver.hpp>
#include "factions/influence.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

sf::String Application::utf8(const std::string& value) {
    return sf::String::fromUtf8(value.begin(), value.end());
}

// Форматирует число с заданной точностью
std::string Application::fixed(double value, int precision) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

// Добавляет инженерный префикс единицы
std::string Application::engineering(double value, const char* unit) {
    const double absolute = std::abs(value);
    if (absolute >= 1e9) return fixed(value / 1e9, 2) + " G" + unit;
    if (absolute >= 1e6) return fixed(value / 1e6, 2) + " M" + unit;
    if (absolute >= 1e3) return fixed(value / 1e3, 2) + " k" + unit;
    return fixed(value, 2) + " " + unit;
}

// Возвращает имя оружия для HUD
const char* Application::weapon_name(sim::WeaponType weapon) {
    if (weapon == sim::WeaponType::StandardMissile) return "STD MISSILE";
    if (weapon == sim::WeaponType::HomingMissile) return "HOMING";
    return "RAILGUN";
}

// Возвращает имя класса корабля
const char* Application::class_name(sim::SpacecraftClass type) {
    if (type == sim::SpacecraftClass::Interceptor) {
        return "INTERCEPTOR";
    }

    if (type == sim::SpacecraftClass::MediumCruiser) {
        return "MEDIUM CRUISER";
    }

    return "HEAVY BATTLESHIP";
}

// Возвращает состояние коррекции орбиты
const char* Application::stationkeeping_name(sim::StationkeepingState state) {
    if (state == sim::StationkeepingState::Off) {
        return "OFF";
    }

    if (state == sim::StationkeepingState::Correcting) {
        return "CORRECTING";
    }

    return "IDLE";
}

const char* Application::warp_state_name(sim::WarpState state) {
    if (state == sim::WarpState::Preparing) return "PREPARING";
    if (state == sim::WarpState::Opening) return "OPENING";
    if (state == sim::WarpState::Transit) return "TRANSIT";
    if (state == sim::WarpState::Exiting) return "EXITING";
    if (state == sim::WarpState::Cooldown) return "COOLDOWN";
    return "IDLE";
}

// Создает окно, симуляцию и ресурсы
Application::Application(const std::filesystem::path& executable_path)
    : window(sf::VideoMode(1280, 720), utf8("Орбитальный комплекс — симулятор"), sf::Style::Default),
      simulation_state(42),
      executable_directory(std::filesystem::absolute(executable_path).parent_path()) {
    window.setVerticalSyncEnabled(true);
    window.setKeyRepeatEnabled(false);
    load_assets();
    create_stars();
    follow_ship();
    observed_active_system_id = simulation_state.active_star_system_id_value();
}

// Запускает главный цикл приложения
bool Application::start_civilian_session() {
    const auto& beacons = simulation_state.active_star_system().navigation_beacons;
    const auto pickup = std::ranges::find(beacons, "Earth: beacon 1", &sim::NavigationBeacon::name);
    const auto survey = std::ranges::find(beacons, "Mars: beacon 1", &sim::NavigationBeacon::name);
    const auto delivery = std::ranges::find(beacons, "Saturn: beacon 1", &sim::NavigationBeacon::name);
    if (pickup == beacons.end() || survey == beacons.end() || delivery == beacons.end()) return false;
    auto& cargo = simulation_state.active_spacecraft();
    const auto scout_entry = std::ranges::find_if(simulation_state.spacecrafts(), [&](const auto& candidate) {
        return candidate.id != cargo.id && candidate.alive()
            && candidate.current_system_id == cargo.current_system_id;
    });
    if (scout_entry == simulation_state.spacecrafts().end()) return false;
    auto* scout = simulation_state.find_spacecraft(scout_entry->id);
    if (!scout) return false;
    if (cargo.docked() && !simulation_state.try_toggle_docking().success) return false;
    if (scout->docked() && !simulation_state.try_toggle_docking_for_ship(scout->id).success) return false;
    const auto place = [](sim::Spacecraft& ship, const sim::NavigationBeacon& beacon) {
        ship.body.position = ship.previous_position = beacon.body.position;
        ship.body.velocity = beacon.body.velocity;
    };
    place(cargo, *pickup);
    place(*scout, *survey);
    auto session = std::make_unique<sim::AgentSimulation>(simulation_state);
    sim::CivilianTask cargo_task{}, scout_task{};
    cargo_task.id = 1;
    cargo_task.role = agents::Role::Cargo;
    cargo_task.pickup = pickup->id;
    cargo_task.objectives = {delivery->id};
    scout_task.id = 2;
    scout_task.role = agents::Role::Scout;
    scout_task.pickup = survey->id;
    scout_task.objectives = {delivery->id, survey->id};
    scout_task.use_a_star = true;
    if (!session->assign(cargo.id, std::move(cargo_task), pickup->id)
        || !session->assign(scout->id, std::move(scout_task), survey->id)) return false;
    for (const auto& station : simulation_state.stations()) {
        const auto* system = simulation_state.find_star_system(station.current_system_id);
        if (!system || system->navigation_beacons.empty()) continue;
        const auto waypoint = std::ranges::min_element(system->navigation_beacons, {}, [&](const auto& beacon) {
            return (beacon.body.position - station.body.position).length();
        });
        session->add_service({station.id, waypoint->id, 1000, 100});
    }
    civilian_agents = std::move(session);
    follow_ship();
    show_status("Гражданская сессия: Tab — корабль, F8 — передача управления");
    return true;
}

bool Application::player_owns_active_ship() const {
    const auto* agent = civilian_agents
        ? civilian_agents->inspect(simulation_state.active_spacecraft_id_value()) : nullptr;
    return !agent || agent->control.permit().owner == agents::Controller::Player;
}

int Application::run(bool civilian_session, bool smoke) {
    if (civilian_session && !start_civilian_session()) {
        std::cerr << "Civilian session: unable to initialize Cargo and Scout\n";
        return 1;
    }
    sf::Clock clock;
    sim::FixedStepDriver driver;
    bool smoke_take_requested = false;
    bool smoke_return_requested = false;
    bool smoke_player_observed = false;
    bool smoke_agent_observed = false;

    // Физика получает одинаковые шаги 1/120 с
    while (window.isOpen()) {
        // Ограничиваем слишком большой кадр после зависания окна
        const auto elapsed_seconds = clock.restart().asSeconds();
        const auto real_frame = static_cast<double>(elapsed_seconds);
        const double frame_time = std::min(0.25, real_frame);
        frames_per_second = frames_per_second <= 0.0 ? 1.0 / std::max(frame_time, 1e-6)
            : frames_per_second * 0.92 + (1.0 / std::max(frame_time, 1e-6)) * 0.08;
        // Сначала обрабатываем ввод, затем накопленные шаги физики
        process_events();
        if (smoke && simulation_state.tick() >= 60 && !smoke_take_requested) {
            handle_key(sf::Keyboard::F8);
            smoke_take_requested = true;
        }
        if (smoke && smoke_take_requested && simulation_state.tick() >= 100 && player_owns_active_ship()) {
            smoke_player_observed = true;
        }
        if (smoke && smoke_player_observed && simulation_state.tick() >= 120 && !smoke_return_requested) {
            handle_key(sf::Keyboard::F8);
            smoke_return_requested = true;
        }
        if (smoke && smoke_return_requested && simulation_state.tick() >= 160 && !player_owns_active_ship()) {
            smoke_agent_observed = true;
        }
        if (smoke && simulation_state.tick() >= 360) {
            const auto cargo = std::ranges::any_of(civilian_agents->trace(),
                [](const auto& entry) { return entry.state.role == agents::Role::Cargo && entry.state.goal.has_value(); });
            const auto scout = std::ranges::any_of(civilian_agents->trace(),
                [](const auto& entry) { return entry.state.role == agents::Role::Scout && entry.state.goal.has_value(); });
            std::cout << "Agents session: cargo=" << cargo << ", scout=" << scout
                << ", handoff=" << smoke_agent_observed << '\n';
            window.close();
            return cargo && scout && smoke_agent_observed ? 0 : 1;
        }
        if (!paused) {
            const sim::ControlState controls = read_controls();
            driver.frame(real_frame, time_warp_values[time_warp_index], false,
                         maximum_steps_per_frame, [&] {
                if (civilian_agents) {
                    civilian_agents->tick(simulation_state.tick());
                    simulation_state.step(sim::constants::fixed_time_step,
                        player_owns_active_ship() ? controls : sim::ControlState{});
                } else {
                    simulation_state.step(sim::constants::fixed_time_step, controls);
                }
            });
            if (driver.behind() && time_warp_index > 0) {
                // Отставание сохраняется, сбрасывается только дальнейшая скорость.
                time_warp_index--;
                show_status("Warp автоматически снижен: процессор не успевает");
            }
        }
        // Камера и эффекты используют реальное время кадра
        sync_strategic_map_after_active_system_change();
        visual_time += frame_time;
        status_timer = std::max(0.0, status_timer - frame_time);
        update_camera(frame_time);
        update_effects(frame_time);
        // Плавно открываем панель активных ракет
        const bool should_show_panel = active_system_missile_count() > 0
            && !missile_panel_hidden;
        missile_panel_open = sim::clamp(missile_panel_open
            + (should_show_panel ? 5.0 : -5.0) * frame_time, 0.0, 1.0);
        render();
    }
    return 0;
}

// Воспроизводит штатный предпросмотр/подтверждение и рисует фазы перелёта.
int Application::run_travel_demo() {
    auto fail = [](const char* reason) {
        std::cerr << "Travel demo: " << reason << '\n';
        return 1;
    };
    auto& ship = simulation_state.active_spacecraft();
    if (ship.docked()) simulation_state.try_toggle_docking();
    simulation_state.asteroids().clear();
    const auto& beacons = simulation_state.active_star_system().navigation_beacons;
    const auto from = std::find_if(beacons.begin(), beacons.end(), [](const auto& beacon) {
        return beacon.name == "Earth: beacon 1";
    });
    const auto to = std::find_if(beacons.begin(), beacons.end(), [](const auto& beacon) {
        return beacon.name == "Saturn: beacon 1";
    });
    if (from == beacons.end() || to == beacons.end()) return fail("missing demo beacons");
    ship.body.position = ship.previous_position = from->body.position;
    ship.body.velocity = from->body.velocity;
    auto preview = simulation_state.preview_warp_routes_to_beacon(to->id, sim::RouteCostMode::Fast);
    if (!preview.success) return fail("preview failed");
    pending_routes = std::move(preview.routes);
    pending_target_beacon = to->id;
    const auto direct = std::find_if(pending_routes.begin(), pending_routes.end(), [](const auto& route) {
        return route.legs.size() == 1;
    });
    if (direct == pending_routes.end()) return fail("no explicit direct route");
    const auto chosen = direct->legs.front();
    select_pending_route(static_cast<std::size_t>(direct - pending_routes.begin()));
    follow_ship();
    render();
    const auto before = ship.warp_energy_j;
    confirm_pending_route();
    if (!ship.warp_drive.active()) return fail("confirmation did not start");
    const auto deadline = chosen.quote.metrics.duration + 40 * travel::ticks_per_second;
    for (travel::Tick i = 0; i < deadline && ship.warp_drive.current_route_index == 0; ++i) {
        simulation_state.step(sim::constants::fixed_time_step, {});
        if (i % travel::ticks_per_second == 0) {
            process_events();
            if (!window.isOpen()) return fail("window closed before arrival");
            follow_ship();
            render();
        }
    }
    if (ship.warp_drive.current_route_index != 1 || ship.warp_drive.route.legs.front().edge != chosen.edge
        || ship.warp_energy_j != before - chosen.quote.metrics.use.energy_j) {
        return fail("arrival, exact edge or debit did not match");
    }
    follow_ship();
    render();
    std::cout << "Travel demo: arrived, EdgeId=" << chosen.edge.value
              << ", energy_j=" << chosen.quote.metrics.use.energy_j << '\n';
    window.close();
    return 0;
}

int Application::run_factions_demo() {
    const auto fail = [](const char* reason) {
        std::cerr << "Factions demo: " << reason << '\n';
        return 1;
    };
    constexpr factions::FactionId union_faction = 1;
    constexpr factions::FactionId traders = 2;
    constexpr factions::FactionId explorers = 3;
    auto& ship = simulation_state.active_spacecraft();
    if (ship.docked()) simulation_state.try_toggle_docking();
    simulation_state.asteroids().clear();
    const auto& beacons = simulation_state.active_star_system().navigation_beacons;
    const auto source = std::find_if(beacons.begin(), beacons.end(), [](const auto& beacon) {
        return beacon.name == "Solar System: interstellar beacon 1";
    });
    const auto& graph = simulation_state.route_graph();
    const auto edge = std::find_if(graph.edges().begin(), graph.edges().end(), [&](const auto& item) {
        const auto* node = graph.find_node(item.from_node_id);
        return source != beacons.end() && node && node->beacon_id == source->id &&
            item.gate_id != 0 && item.name == "Milky Way-Andromeda gateway corridor";
    });
    if (source == beacons.end() || edge == graph.edges().end()) return fail("missing gateway");
    const auto* destination = graph.find_node(edge->to_node_id);
    const auto* system = destination ? simulation_state.find_star_system_for_beacon(destination->beacon_id) : nullptr;
    if (!destination || !system) return fail("missing destination");
    const auto target = destination->beacon_id;
    const auto gate = edge->gate_id;
    const auto chosen_edge = edge->id;
    const factions::AccessObject object{factions::ObjectKind::Gate, gate};

    ship.body.position = ship.previous_position = source->body.position;
    ship.body.velocity = source->body.velocity;
    simulation_state.set_gate_policy(gate, {factions::AccessPolicy::Allied, union_faction});
    simulation_state.set_system_controller(system->id, union_faction);
    auto& diplomacy = simulation_state.diplomacy();
    diplomacy.set_allied(union_faction, traders, true);
    diplomacy.set_relationship(traders, union_faction, -40.0);
    diplomacy.set_relationship(union_faction, traders, 30.0);
    const auto preview = [&] {
        return simulation_state.preview_warp_routes_to_beacon(target, sim::RouteCostMode::Fast);
    };
    const auto includes_gate = [&](const auto& routes) {
        return std::any_of(routes.begin(), routes.end(), [&](const auto& route) {
            return std::any_of(route.legs.begin(), route.legs.end(), [&](const auto& leg) {
                return leg.edge == chosen_edge;
            });
        });
    };
    simulation_state.set_ship_faction(ship.id, union_faction);
    const auto owner = preview();
    const double owner_risk = simulation_state.edge_risk_for_ship(ship.id, *edge);
    simulation_state.set_ship_faction(ship.id, traders);
    const auto ally = preview();
    const double ally_risk = simulation_state.edge_risk_for_ship(ship.id, *edge);
    simulation_state.set_ship_faction(ship.id, explorers);
    const auto outsider = preview();
    if (!includes_gate(owner.routes) || !includes_gate(ally.routes) || includes_gate(outsider.routes)
        || !(ally_risk > owner_risk)) return fail("unexpected policy or risk result");

    const auto& nodes = graph.nodes();
    const auto dense = [&](std::uint32_t id) {
        return static_cast<std::size_t>(std::find_if(nodes.begin(), nodes.end(),
            [id](const auto& node) { return node.id == id; }) - nodes.begin());
    };
    const auto from_index = dense(edge->from_node_id);
    const auto to_index = dense(edge->to_node_id);
    const std::array sources{
        factions::InfluenceSource{union_faction, from_index, 1.0},
        factions::InfluenceSource{traders, from_index, 1.0},
        factions::InfluenceSource{explorers, from_index, 0.001},
    };
    simulation_state.set_gate_policy(gate, {factions::AccessPolicy::Closed, union_faction});
    const auto influence = simulation_state.faction_influence(sources, 0.0);
    simulation_state.set_gate_policy(gate, {factions::AccessPolicy::Allied, union_faction});
    if (factions::classify_influence(influence, from_index).status != factions::InfluenceStatus::Disputed
        || factions::classify_influence(influence, to_index).status != factions::InfluenceStatus::Neutral) {
        return fail("unexpected territory classes");
    }

    simulation_state.set_ship_faction(ship.id, traders);
    const auto route = std::find_if(ally.routes.begin(), ally.routes.end(), [&](const auto& item) {
        return item.legs.size() == 1 && item.legs.front().edge == chosen_edge;
    });
    if (route == ally.routes.end()) return fail("missing exact gateway leg");
    pending_routes = {*route};
    pending_target_beacon = target;
    select_pending_route(0);
    window.setTitle("M6 | Union and Traders: gate allowed | Explorers: denied | Origin: disputed");
    follow_ship();
    render();

    const double energy_before = ship.warp_energy_j;
    simulation_state.faction_permits().set(ship.id, object, false);
    simulation_state.step(sim::constants::fixed_time_step, {});
    if (includes_gate(preview().routes) ||
        simulation_state.start_warp_route_for_ship(ship.id, *route, false).success ||
        ship.warp_drive.active() || ship.warp_energy_j != energy_before) {
        return fail("stale route bypassed gate restriction or debited energy");
    }
    pending_routes.clear();
    pending_target_beacon.reset();
    window.setTitle("M6 | Traders: access revoked | stale route rejected | no energy debit");
    follow_ship();
    render();
    std::cout << "Factions demo: EdgeId=" << chosen_edge.value
              << ", owner and ally allowed, outsider and revoked ship denied"
              << ", risk owner=" << owner_risk << ", ally=" << ally_risk
              << ", origin=disputed, destination=neutral, no energy debit\n";
    window.close();
    return 0;
}

// Загружает текстуру из каталогов запуска
bool Application::load_texture(sf::Texture& texture, const std::string& name) {
    const std::array<std::filesystem::path, 4> paths{
        executable_directory / "assets" / name,
        executable_directory / ".." / "assets" / name,
        executable_directory / ".." / ".." / "assets" / name,
        std::filesystem::path("assets") / name
    };

    for (const std::filesystem::path& path : paths) {
        if (texture.loadFromFile(path.string())) {
            texture.setSmooth(true);
            return true;
        }
    }
    return false;
}

// Загружает шрифт и спрайты
void Application::load_assets() {
    const std::array<std::filesystem::path, 8> fonts{
        executable_directory / "assets" / "GolosText.ttf",
        executable_directory / ".." / "assets" / "GolosText.ttf",
        std::filesystem::path("assets") / "GolosText.ttf",
        executable_directory / "assets" / "DejaVuSans.ttf",
        std::filesystem::path("assets") / "DejaVuSans.ttf",
        "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    };
    // Сначала ищем шрифт проекта, затем системный
    for (const std::filesystem::path& path : fonts) {
        if (font.loadFromFile(path.string())) { font_loaded = true; break; }
    }

    // Загружаем спрайты с процедурным запасным вариантом
    interceptor_loaded = load_texture(interceptor_texture, "ship.png");
    cruiser_loaded = load_texture(cruiser_texture, "heavy_cruiser.png");
    battleship_loaded = load_texture(battleship_texture, "heavy_battleship.png");
    station_loaded = load_texture(station_texture, "station.png");
    trappist_station_loaded = load_texture(
        trappist_station_texture,
        "trappist_research_station.png"
    );
    andromeda_station_loaded = load_texture(
        andromeda_station_texture,
        "andromeda_bastion.png"
    );
    standard_missile_loaded = load_texture(standard_missile_texture, "standard_missile.png");
    homing_missile_loaded = load_texture(homing_missile_texture, "homing_missile.png");
    heavy_standard_missile_loaded = load_texture(
        heavy_standard_missile_texture,
        "heavy_standard_missile.png"
    );
    heavy_homing_missile_loaded = load_texture(
        heavy_homing_missile_texture,
        "heavy_homing_missile.png"
    );
}

// Создает постоянный фон из звезд
void Application::create_stars() {
    // Фиксированный seed сохраняет одинаковый фон
    std::mt19937 random(20260621);
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    for (int i = 0; i < 260; ++i) stars.push_back({unit(random), unit(random), unit(random)});
}

// Создает частицы в точке события
void Application::spawn_burst(const sim::SimulationEvent& event, int count, sf::Color color,
                double speed, double lifetime, double size) {
    // Разбрасываем частицы в случайных направлениях
    for (int i = 0; i < count; ++i) {
        const double angle = effect_angle(effect_random);
        const double factor = 0.25 + 0.75 * effect_unit(effect_random);
        EffectParticle particle;
        particle.current_system_id = event.current_system_id;
        particle.position = event.position;
        particle.velocity = event.velocity
            + sim::Vec2{std::cos(angle), std::sin(angle)} * (speed * factor);
        particle.lifetime = lifetime * (0.55 + 0.75 * effect_unit(effect_random));
        particle.size = size * (0.45 + 0.85 * effect_unit(effect_random));
        particle.color = color;
        particles.push_back(particle);
    }
}

// Обновляет события и частицы
void Application::update_effects(double dt) {
    // Частицы не влияют на физику
    for (const auto& event : simulation_state.consume_events()) {
        if (event.current_system_id
            != simulation_state.active_star_system_id_value()) {
            continue;
        }

        switch (event.type) {
            case sim::SimulationEventType::ShieldImpact:
                spawn_burst(event, 18, sf::Color(75, 205, 255, 220),
                           45.0, 0.65, 2.8);
                break;
            case sim::SimulationEventType::StationImpact:
                spawn_burst(event, 38, sf::Color(255, 155, 65, 235),
                           90.0, 1.2, 4.0);
                break;
            case sim::SimulationEventType::AsteroidDestroyed:
                spawn_burst(event, 30, sf::Color(210, 155, 95, 235),
                           75.0, 1.0, 3.3);
                break;
            case sim::SimulationEventType::SpacecraftDestroyed:
                spawn_burst(event, 90, sf::Color(255, 105, 45, 245),
                           125.0, 1.8, 5.0);
                spawn_burst(event, 38, sf::Color(175, 225, 255, 230),
                           80.0, 1.1, 3.0);
                if (event.entity_id == simulation_state.active_spacecraft_id_value()) {
                    show_status("Корабль уничтожен. Tab — другой корабль, R — перезапуск");
                }
                break;
            case sim::SimulationEventType::CelestialImpact:
                spawn_burst(event, 110, sf::Color(255, 125, 55, 245),
                            160.0, 2.0, 6.0);
                break;
        }
    }
    // Двигаем и плавно тормозим живые частицы
    for (auto& particle : particles) {
        particle.age += dt;
        particle.position += particle.velocity * dt;
        particle.velocity *= std::pow(0.45, dt);
    }
    // Удаляем завершившиеся эффекты
    particles.erase(std::remove_if(particles.begin(), particles.end(),
        [](const EffectParticle& particle) { return particle.age >= particle.lifetime; }),
        particles.end());
}

// Показывает временное сообщение
void Application::show_status(const std::string& text) {
    status_message = text;
    status_timer = 2.8;
}

// Запускает приложение и обрабатывает ошибки
int main(int argument_count, char* arguments[]) {
    try {
        const std::filesystem::path executable_path = argument_count > 0
            ? arguments[0]
            : "space_sim";
        Application application(executable_path);
        if (argument_count == 2 && std::string(arguments[1]) == "--strategy-session")
            return application.run_strategy_session();
        if (argument_count == 2 && std::string(arguments[1]) == "--strategy-demo")
            return application.run_strategy_demo();
        if (argument_count == 2 && std::string(arguments[1]) == "--agents-session")
            return application.run(true);
        if (argument_count == 2 && std::string(arguments[1]) == "--agents-session-smoke")
            return application.run(true, true);
        if (argument_count == 2 && std::string(arguments[1]) == "--factions-demo")
            return application.run_factions_demo();
        if (argument_count == 2 && std::string(arguments[1]) == "--scale-world-demo")
            return application.run_populated_scale_demo();
        if (argument_count == 2 && std::string(arguments[1]) == "--scale-demo-pan")
            return application.run_agents_demo(true, true);
        if (argument_count == 2 && std::string(arguments[1]) == "--scale-demo")
            return application.run_agents_demo(true);
        if (argument_count == 2 && std::string(arguments[1]) == "--agents-demo")
            return application.run_agents_demo();
        if (argument_count == 3 && std::string(arguments[1]) == "--world-demo")
            return application.run_world_demo(arguments[2]);
        return argument_count == 2 && std::string(arguments[1]) == "--travel-demo"
            ? application.run_travel_demo() : application.run();
    } catch (const std::exception& error) {
        std::cerr << "Fatal error: " << error.what() << '\n';
        return 1;
    }
}
