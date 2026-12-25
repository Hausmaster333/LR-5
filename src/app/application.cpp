#include "sim/agents/agent_simulation.hpp"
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

Application::Application(const std::filesystem::path& executable_path, sim::Frontier& session)
    : window(sf::VideoMode(1280, 720), utf8("NEXUS"), sf::Style::Default),
      game(session),
      simulation_state(game.world()),
      executable_directory(std::filesystem::absolute(executable_path).parent_path()) {
    if (!simulation_state.active_pilot()) throw std::invalid_argument("missing pilot");
    window.setVerticalSyncEnabled(true);
    window.setKeyRepeatEnabled(false);
    load_assets();
    create_stars();
    prepare_sky();
    camera.zoom = 3.0;
    follow_ship();
    observed_active_system_id = simulation_state.active_star_system_id_value();
}

Application::~Application() = default;

bool Application::player_owns_active_ship() const {
    const auto agent = game.civilians().inspect(simulation_state.active_spacecraft_id_value());
    return !agent || agent->permit.owner == agents::Controller::Player;
}

int Application::run() {
    sf::Clock clock;
    sim::FixedStepDriver driver;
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
        if (!paused) {
            const sim::ControlState controls = read_controls();
            driver.frame(real_frame, time_warp_values[time_warp_index], false,
                         maximum_steps_per_frame, [&] {
                const auto input = player_owns_active_ship() ? controls : sim::ControlState{};
                game.step(input);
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
