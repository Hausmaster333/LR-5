#include "sim/agents/agent_simulation.hpp"
#include "scenarios/lr5.hpp"
#include "app/application.hpp"
#include <sim/fixed_step_driver.hpp>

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

Application::Application(const std::filesystem::path& executable_path, app::PresentationProfile profile)
    : window(sf::VideoMode(1280, 720), utf8("Орбитальный комплекс — симулятор"), sf::Style::Default),
      presentation(std::move(profile)), simulation_state(presentation.build_world(), 42),
      executable_directory(std::filesystem::absolute(executable_path).parent_path()) {
    refresh_session_beacon_labels();
    window.setVerticalSyncEnabled(true);
    window.setKeyRepeatEnabled(false);
    load_assets();
    create_stars();
    follow_ship();
    observed_active_system_id = simulation_state.active_star_system_id_value();
}

void Application::refresh_session_beacon_labels() {
    // Вычисляем только для исходного каталога принятой сессии.
    // Маяки, добавленные позже, сохраняют полное имя.
    std::unordered_map<std::uint32_t, std::string> labels;
    if (presentation.initial_beacon_label) {
        for (const auto& galaxy : simulation_state.universe().galaxies) {
            for (const auto& system : galaxy.star_systems) {
                for (const auto& beacon : system.navigation_beacons) {
                    if (!presentation.beacon_labels.contains(beacon.id)) {
                        labels.emplace(beacon.id, presentation.initial_beacon_label(beacon));
                    }
                }
            }
        }
    }
    session_beacon_labels.swap(labels);
}

Application::~Application() = default;

// Запускает главный цикл приложения
bool Application::start_civilian_session() {
    if (!presentation.lr5_demonstrations) {
        show_status("У профиля нет ролей учебной гражданской сессии");
        return false;
    }
    scenarios::reset_lr5_civilian_session(simulation_state, simulation_state.seed());
    refresh_session_beacon_labels();
    const auto* pickup = simulation_state.find_beacon(scenarios::lr5_earth_beacon);
    const auto* survey = simulation_state.find_beacon(scenarios::lr5_mars_beacon);
    const auto* delivery = simulation_state.find_beacon(scenarios::lr5_saturn_beacon);
    if (!pickup || !survey || !delivery ||
        !simulation_state.find_spacecraft(scenarios::lr5_scout_ship)) return false;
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
    if (!session->assign(scenarios::lr5_cargo_ship, std::move(cargo_task), pickup->id)
        || !session->assign(scenarios::lr5_scout_ship, std::move(scout_task), survey->id)) return false;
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
    const auto agent = civilian_agents
        ? civilian_agents->inspect(simulation_state.active_spacecraft_id_value()) : std::nullopt;
    return !agent || agent->permit.owner == agents::Controller::Player;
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
    const auto drive_smoke_handoff = [&] {
        // Проверяем реальные переходы владения на тиках, а не на кадрах рендера.
        const auto tick = simulation_state.tick();
        if (tick >= 60 && !smoke_take_requested) {
            handle_key(sf::Keyboard::F8);
            smoke_take_requested = true;
        }
        if (smoke_take_requested && tick >= 100 && player_owns_active_ship()) {
            smoke_player_observed = true;
        }
        if (smoke_player_observed && tick >= 120 && !smoke_return_requested) {
            handle_key(sf::Keyboard::F8);
            smoke_return_requested = true;
        }
        if (smoke_return_requested && tick >= 160 && !player_owns_active_ship()) {
            smoke_agent_observed = true;
        }
    };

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
                if (smoke) {
                    if (simulation_state.tick() >= 360) return;
                    drive_smoke_handoff();
                }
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

// Показывает временное сообщение
void Application::show_status(const std::string& text) {
    status_message = text;
    status_timer = 2.8;
}
