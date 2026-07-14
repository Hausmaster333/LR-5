#include "app/CameraController.hpp"
#include "sim/Simulation.hpp"

#include <SFML/Graphics.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

// Преобразует UTF-8 строку для SFML
sf::String utf8(const std::string& value) {
    return sf::String::fromUtf8(value.begin(), value.end());
}

// Форматирует число с заданной точностью
std::string fixed(double value, int precision = 1) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

// Добавляет инженерный префикс единицы
std::string engineering(double value, const char* unit) {
    const double absolute = std::abs(value);
    if (absolute >= 1e9) return fixed(value / 1e9, 2) + " G" + unit;
    if (absolute >= 1e6) return fixed(value / 1e6, 2) + " M" + unit;
    if (absolute >= 1e3) return fixed(value / 1e3, 2) + " k" + unit;
    return fixed(value, 2) + " " + unit;
}

// Возвращает имя оружия для HUD
const char* weapon_name(sim::WeaponType weapon) {
    if (weapon == sim::WeaponType::StandardMissile) return "STD MISSILE";
    if (weapon == sim::WeaponType::HomingMissile) return "HOMING";
    return "RAILGUN";
}

// Возвращает имя класса корабля
const char* class_name(sim::SpacecraftClass type) {
    if (type == sim::SpacecraftClass::Interceptor) {
        return "INTERCEPTOR";
    }

    if (type == sim::SpacecraftClass::MediumCruiser) {
        return "MEDIUM CRUISER";
    }

    return "HEAVY BATTLESHIP";
}

// Возвращает состояние коррекции орбиты
const char* stationkeeping_name(sim::StationkeepingState state) {
    if (state == sim::StationkeepingState::Off) {
        return "OFF";
    }

    if (state == sim::StationkeepingState::Correcting) {
        return "CORRECTING";
    }

    return "IDLE";
}

const char* warp_state_name(sim::WarpState state) {
    if (state == sim::WarpState::Preparing) return "PREPARING";
    if (state == sim::WarpState::Opening) return "OPENING";
    if (state == sim::WarpState::Transit) return "TRANSIT";
    if (state == sim::WarpState::Exiting) return "EXITING";
    if (state == sim::WarpState::Cooldown) return "COOLDOWN";
    return "IDLE";
}

enum class StrategicMapLevel {
    StarSystem,
    Galaxy,
    Universe
};

class Application {
public:
    // Создает окно, симуляцию и ресурсы
    explicit Application(const std::filesystem::path& executable_path)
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
    int run() {
        sf::Clock clock;
        double accumulator = 0.0;

        // Физика получает одинаковые шаги 1/120 с
        while (window.isOpen()) {
            // Ограничиваем слишком большой кадр после зависания окна
            const double frame_time = std::min(0.25f, clock.restart().asSeconds());
            frames_per_second = frames_per_second <= 0.0 ? 1.0 / std::max(frame_time, 1e-6)
                : frames_per_second * 0.92 + (1.0 / std::max(frame_time, 1e-6)) * 0.08;
            // Сначала обрабатываем ввод, затем накопленные шаги физики
            process_events();
            if (!paused) {
                accumulator += frame_time * time_warp_values[time_warp_index];
                const sim::ControlState controls = read_controls();

                int physics_steps = 0;

                while (accumulator >= sim::constants::fixed_time_step
                    && physics_steps < maximum_steps_per_frame) {
                    simulation_state.step(sim::constants::fixed_time_step, controls);
                    accumulator -= sim::constants::fixed_time_step;
                    physics_steps++;
                }

                if (accumulator >= sim::constants::fixed_time_step
                    && time_warp_index > 0) {
                    // Снижаем warp, если кадр не успевает обработать очередь
                    time_warp_index--;
                    show_status("Warp автоматически снижен: процессор не успевает");
                }
            } else {
                accumulator = 0.0;
            }
            // Камера и эффекты используют реальное время кадра
            sync_strategic_map_after_active_system_change();
            visual_time += frame_time;
            status_timer = std::max(0.0, status_timer - frame_time);
            update_camera(frame_time);
            if (!strategic_map_visible()) {
                simulation_state.maintain_asteroid_field(camera.position, visible_world_radius());
            }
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

private:
    struct Star { float x; float y; float brightness; };
    struct EffectParticle {
        std::uint32_t current_system_id{0};
        sim::Vec2 position{};
        sim::Vec2 velocity{};
        double age{0.0};
        double lifetime{1.0};
        double size{2.0};
        sf::Color color{sf::Color::White};
    };

    struct LabelCandidate {
        std::string text;
        sf::Vector2f position{};
        float size{10.0f};
        sf::Color color{sf::Color::White};
        int priority{0};
    };

    // Загружает текстуру из каталогов запуска
    bool load_texture(sf::Texture& texture, const std::string& name) {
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
    void load_assets() {
        const std::array<std::filesystem::path, 5> fonts{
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
    void create_stars() {
        // Фиксированный seed сохраняет одинаковый фон
        std::mt19937 random(20260621);
        std::uniform_real_distribution<float> unit(0.0f, 1.0f);
        for (int i = 0; i < 260; ++i) stars.push_back({unit(random), unit(random), unit(random)});
    }

    // Создает частицы в точке события
    void spawn_burst(const sim::SimulationEvent& event, int count, sf::Color color,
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
    void update_effects(double dt) {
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

    // Вычисляет масштаб интерфейса
    float ui_scale() const {
        const sf::Vector2u size = window.getSize();
        const float scale = std::min(size.x / 1280.0f, size.y / 720.0f);
        return std::max(1.0f, std::min(scale, 2.25f));
    }

    // Возвращает центр окна в пикселях
    sf::Vector2f screen_center() const {
        const sf::Vector2u size = window.getSize();
        return {size.x * 0.5f, size.y * 0.5f};
    }

    // Переводит мировую координату в экранную
    sf::Vector2f world_to_screen(const sim::Vec2& point) const {
        const sf::Vector2f center = screen_center();
        return {center.x + static_cast<float>((point.x - camera.position.x) * zoom),
                center.y - static_cast<float>((point.y - camera.position.y) * zoom)};
    }

    // Переводит координату курсора в мировую
    sim::Vec2 screen_to_world(sf::Vector2i point) const {
        const sf::Vector2f center = screen_center();
        return {camera.position.x + (point.x - center.x) / zoom,
                camera.position.y - (point.y - center.y) / zoom};
    }

    // Возвращает видимый радиус мира
    double visible_world_radius() const {
        const sf::Vector2u size = window.getSize();
        return 0.5 * std::sqrt(static_cast<double>(size.x) * size.x
            + static_cast<double>(size.y) * size.y) / zoom;
    }

    // Показывает, что масштаб уже достаточно дальний для слоя Солнечной системы
    bool strategic_map_visible() const {
        return camera.mode == CameraMode::StrategicMap;
    }

    const sim::StarSystem* strategic_system() const {
        if (strategic_system_id != 0) {
            return simulation_state.find_star_system(strategic_system_id);
        }

        return &simulation_state.active_star_system();
    }

    const sim::Galaxy* strategic_galaxy() const {
        if (strategic_galaxy_id != 0) {
            for (const sim::Galaxy& galaxy : simulation_state.universe().galaxies) {
                if (galaxy.id == strategic_galaxy_id) {
                    return &galaxy;
                }
            }
        }

        if (const sim::StarSystem* system = strategic_system()) {
            return simulation_state.find_galaxy_for_system(system->id);
        }

        return nullptr;
    }

    bool active_system_is_solar() const {
        return simulation_state.active_star_system_id_value()
            == simulation_state.solar_system().id;
    }

    std::size_t active_system_missile_count() const {
        const std::uint32_t system_id = simulation_state.active_star_system_id_value();

        return static_cast<std::size_t>(std::count_if(
            simulation_state.missiles().begin(),
            simulation_state.missiles().end(),
            [system_id](const sim::Missile& missile) {
                return missile.current_system_id == system_id;
            }
        ));
    }

    const sim::Missile* active_system_missile_at(std::size_t requested_index) const {
        const std::uint32_t system_id = simulation_state.active_star_system_id_value();
        std::size_t current_index = 0;

        for (const sim::Missile& missile : simulation_state.missiles()) {
            if (missile.current_system_id != system_id) {
                continue;
            }

            if (current_index == requested_index) {
                return &missile;
            }

            current_index++;
        }

        return nullptr;
    }

    bool is_interstellar_beacon(const sim::NavigationBeacon& beacon) const {
        return beacon.type == sim::NavigationBeaconType::Interstellar;
    }

    // Возвращает камеру к кораблю
    void follow_ship() {
        camera.follow_ship(simulation_state.active_spacecraft().body.position);
    }

    void return_to_ship() {
        if (strategic_map_visible()) {
            clear_route_preview();
            zoom = 1.0;
        }

        follow_ship();
    }

    sim::Vec2 system_map_center(const sim::StarSystem& system) const {
        return system.celestial_bodies.empty()
            ? sim::Vec2{}
            : system.celestial_bodies.front().body.position;
    }

    double system_map_zoom(const sim::StarSystem& system) const {
        const sf::Vector2u size = window.getSize();
        const double view_size = static_cast<double>(std::min(size.x, size.y));
        const sim::Vec2 center = system_map_center(system);
        double maximum_distance = 1.0e9;

        for (const sim::CelestialBody& body : system.celestial_bodies) {
            maximum_distance = std::max(maximum_distance, (body.body.position - center).length());
        }

        for (const sim::NavigationBeacon& beacon : system.navigation_beacons) {
            maximum_distance = std::max(
                maximum_distance,
                (beacon.body.position - center).length()
            );
        }

        const sim::Spacecraft& ship = simulation_state.active_spacecraft();

        if (ship.current_system_id == system.id) {
            maximum_distance = std::max(
                maximum_distance,
                (ship.body.position - center).length()
            );
        }

        return view_size / (maximum_distance * 2.4);
    }

    sim::Vec2 galaxy_map_center(const sim::Galaxy& galaxy) const {
        sim::Vec2 center;

        for (const sim::StarSystem& system : galaxy.star_systems) {
            center += system.interstellar_position_ly;
        }

        if (!galaxy.star_systems.empty()) {
            center /= static_cast<double>(galaxy.star_systems.size());
        }

        return center;
    }

    double galaxy_map_zoom(const sim::Galaxy& galaxy) const {
        const sim::Vec2 center = galaxy_map_center(galaxy);
        double maximum_distance = 12.0;

        for (const sim::StarSystem& system : galaxy.star_systems) {
            maximum_distance = std::max(
                maximum_distance,
                (system.interstellar_position_ly - center).length()
            );
        }

        return static_cast<double>(std::min(window.getSize().x, window.getSize().y))
            / (maximum_distance * 2.7);
    }

    sim::Vec2 universe_map_center() const {
        const auto& galaxies = simulation_state.universe().galaxies;
        sim::Vec2 center;

        for (const sim::Galaxy& galaxy : galaxies) {
            center += galaxy.universe_position_ly;
        }

        if (!galaxies.empty()) {
            center /= static_cast<double>(galaxies.size());
        }

        return center;
    }

    double universe_map_zoom() const {
        const auto& galaxies = simulation_state.universe().galaxies;
        const sim::Vec2 center = universe_map_center();
        double maximum_distance = 1.0;

        for (const sim::Galaxy& galaxy : galaxies) {
            maximum_distance = std::max(
                maximum_distance,
                (galaxy.universe_position_ly - center).length()
            );
        }

        return static_cast<double>(std::min(window.getSize().x, window.getSize().y))
            / (maximum_distance * 2.4);
    }

    void open_system_map(std::uint32_t system_id, bool fit_view = true) {
        const sim::StarSystem* system = simulation_state.find_star_system(system_id);

        if (!system) {
            show_status("Звёздная система карты не найдена");
            return;
        }

        strategic_map_level = StrategicMapLevel::StarSystem;
        strategic_system_id = system->id;

        if (const sim::Galaxy* galaxy = simulation_state.find_galaxy_for_system(system->id)) {
            strategic_galaxy_id = galaxy->id;
        }

        camera.show_strategic_map(
            fit_view ? system_map_center(*system) : camera.position
        );

        if (fit_view) {
            zoom = system_map_zoom(*system);
        }
    }

    double local_entry_zoom() const {
        return 0.5 * std::hypot(
            static_cast<double>(window.getSize().x),
            static_cast<double>(window.getSize().y)
        ) / 1.6e9;
    }

    double local_exit_zoom() const {
        return 0.5 * std::hypot(
            static_cast<double>(window.getSize().x),
            static_cast<double>(window.getSize().y)
        ) / 2.2e9;
    }

    bool tactical_beacons_visible() const {
        return visible_world_radius() <= 2.0e9;
    }

    void enter_local_view_from_system_map() {
        camera.enter_free_mode();
        show_status("Локальная область");
    }

    void open_galaxy_map(std::uint32_t galaxy_id, std::optional<sim::Vec2> forced_center = std::nullopt) {
        const sim::Galaxy* selected = nullptr;

        for (const sim::Galaxy& galaxy : simulation_state.universe().galaxies) {
            if (galaxy.id == galaxy_id) {
                selected = &galaxy;
                break;
            }
        }

        if (!selected) {
            show_status("Галактика карты не найдена");
            return;
        }

        strategic_map_level = StrategicMapLevel::Galaxy;
        strategic_galaxy_id = selected->id;
        camera.show_strategic_map(forced_center.value_or(galaxy_map_center(*selected)));
        zoom = galaxy_map_zoom(*selected);
    }

    void open_universe_map(std::optional<sim::Vec2> forced_center = std::nullopt) {
        const auto& galaxies = simulation_state.universe().galaxies;

        if (galaxies.empty()) {
            return;
        }

        strategic_map_level = StrategicMapLevel::Universe;
        camera.show_strategic_map(forced_center.value_or(universe_map_center()));
        zoom = universe_map_zoom();
    }

    // Переключает карту текущей системы
    void toggle_solar_map() {
        if (strategic_map_visible() && strategic_map_level == StrategicMapLevel::StarSystem) {
            clear_route_preview();
            zoom = 1.0;
            follow_ship();
            show_status("Карта закрыта");
            return;
        }

        open_system_map(simulation_state.active_star_system_id_value());
        show_status("Карта системы: ЛКМ по маяку строит маршруты");
    }

    void toggle_interstellar_map() {
        if (strategic_map_visible() && strategic_map_level != StrategicMapLevel::StarSystem) {
            clear_route_preview();
            zoom = 1.0;
            follow_ship();
            show_status("Стратегическая карта закрыта");
            return;
        }

        open_universe_map();
        show_status("Карта вселенной: колесо приближает к галактикам и системам");
    }

    void sync_strategic_map_to_active_ship(StrategicMapLevel preferred_level) {
        const std::uint32_t active_system_id = simulation_state.active_star_system_id_value();
        const sim::StarSystem* system = simulation_state.find_star_system(active_system_id);

        if (!system) {
            return;
        }

        strategic_system_id = active_system_id;

        const sim::Galaxy* galaxy = simulation_state.find_galaxy_for_system(active_system_id);

        if (galaxy) {
            strategic_galaxy_id = galaxy->id;
        }

        if (preferred_level == StrategicMapLevel::StarSystem) {
            open_system_map(active_system_id);
            return;
        }

        if (preferred_level == StrategicMapLevel::Galaxy && galaxy) {
            open_galaxy_map(galaxy->id, system->interstellar_position_ly);
            return;
        }

        if (preferred_level == StrategicMapLevel::Universe) {
            strategic_map_level = StrategicMapLevel::Universe;
        }
    }

    void sync_strategic_map_after_active_system_change() {
        const std::uint32_t active_system_id = simulation_state.active_star_system_id_value();

        if (observed_active_system_id == active_system_id) {
            return;
        }

        observed_active_system_id = active_system_id;

        if (strategic_map_visible()) {
            sync_strategic_map_to_active_ship(strategic_map_level);
        }
    }

    void update_strategic_map_lod(sf::Vector2i focus_screen_point) {
        if (!strategic_map_visible()) {
            const sim::StarSystem& active_system = simulation_state.active_star_system();
            const double fit_zoom = system_map_zoom(active_system);

            if (zoom <= local_exit_zoom() || zoom <= fit_zoom * 6.0) {
                open_system_map(active_system.id, false);
            }

            return;
        }

        if (strategic_map_level == StrategicMapLevel::StarSystem) {
            const sim::StarSystem* system = strategic_system();

            if (!system) {
                return;
            }

            const sf::Vector2f ship_screen = world_to_screen(
                simulation_state.active_spacecraft().body.position
            );
            const float focus_distance = std::hypot(
                ship_screen.x - static_cast<float>(focus_screen_point.x),
                ship_screen.y - static_cast<float>(focus_screen_point.y)
            );

            if (system->id == simulation_state.active_star_system_id_value()
                && zoom >= local_entry_zoom()
                && focus_distance <= 180.0f * ui_scale()) {
                enter_local_view_from_system_map();
                return;
            }

            if (zoom < system_map_zoom(*system) * 0.75) {
                open_galaxy_map(strategic_galaxy_id, system->interstellar_position_ly);
            }

            return;
        }

        if (strategic_map_level == StrategicMapLevel::Galaxy) {
            const sim::Galaxy* galaxy = strategic_galaxy();

            if (!galaxy) {
                return;
            }

            const double fit_zoom = galaxy_map_zoom(*galaxy);

            if (zoom < fit_zoom * 0.65 && simulation_state.universe().galaxies.size() > 1) {
                open_universe_map(galaxy->universe_position_ly);
                return;
            }

            const double entry_zoom = std::min(fit_zoom * 1.35, maximum_zoom * 0.75);

            if (zoom <= entry_zoom) {
                return;
            }

            if (galaxy->star_systems.size() == 1) {
                open_system_map(galaxy->star_systems.front().id);
                return;
            }

            const sim::Vec2 focus_position = screen_to_interstellar(focus_screen_point);
            const sim::StarSystem* best_system = nullptr;
            double best_distance = std::max(180.0 / zoom, 0.35);

            for (const sim::StarSystem& system : galaxy->star_systems) {
                const double distance = (system.interstellar_position_ly - focus_position).length();

                if (distance <= best_distance) {
                    best_system = &system;
                    best_distance = distance;
                }
            }

            if (best_system) {
                open_system_map(best_system->id);
            }

            return;
        }

        if (strategic_map_level != StrategicMapLevel::Universe) {
            return;
        }

        if (zoom <= universe_map_zoom() * 1.7) {
            return;
        }

        const sim::Galaxy* best_galaxy = nullptr;
        float best_distance = 130.0f * ui_scale();

        for (const sim::Galaxy& galaxy : simulation_state.universe().galaxies) {
            const sf::Vector2f point = interstellar_to_screen(galaxy.universe_position_ly);
            const float distance = std::hypot(
                point.x - static_cast<float>(focus_screen_point.x),
                point.y - static_cast<float>(focus_screen_point.y)
            );

            if (distance <= best_distance) {
                best_galaxy = &galaxy;
                best_distance = distance;
            }
        }

        if (best_galaxy) {
            open_galaxy_map(best_galaxy->id);
        }
    }

    void update_strategic_map_lod() {
        const sf::Vector2i center{
            static_cast<int>(window.getSize().x / 2),
            static_cast<int>(window.getSize().y / 2)
        };

        update_strategic_map_lod(center);
    }

    void apply_zoom_at_screen_point(double factor, sf::Vector2i screen_point) {
        const sim::Vec2 anchor = screen_to_world(screen_point);
        const sf::Vector2f center = screen_center();

        zoom = sim::clamp(zoom * factor, minimum_zoom, maximum_zoom);
        camera.position.x = anchor.x
            - (static_cast<double>(screen_point.x) - center.x) / zoom;
        camera.position.y = anchor.y
            + (static_cast<double>(screen_point.y) - center.y) / zoom;

        update_strategic_map_lod(screen_point);
    }

    // Обновляет положение камеры
    void update_camera(double dt) {
        if (camera.mode == CameraMode::FollowStation
            && simulation_state.station().current_system_id
                != simulation_state.active_star_system_id_value()) {
            follow_ship();
            show_status("Станция находится в другой звёздной системе");
        }

        // Ищем положение ракеты, если камера следит за ней
        std::optional<sim::Vec2> missile_position;
        if (camera.mode == CameraMode::FollowMissile && camera.followed_missile) {
            if (const auto* missile = simulation_state.find_missile(*camera.followed_missile)) {
                if (missile->current_system_id
                    == simulation_state.active_star_system_id_value()) {
                    missile_position = missile->body.position;
                }
            }
        }

        // Обновляем объект слежения и замечаем исчезновение ракеты
        if (camera.update_tracked_position(simulation_state.active_spacecraft().body.position,
                missile_position, simulation_state.station().structural_origin())) {
            show_status("Отслеживаемая ракета завершила полёт");
        }
        if (camera.mode != CameraMode::Free) return;

        // Стрелки перемещают свободную камеру
        sim::Vec2 direction;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Left)) direction.x -= 1.0;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Right)) direction.x += 1.0;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Up)) direction.y += 1.0;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Down)) direction.y -= 1.0;
        if (direction.length_squared() > 0.0) {
            camera.position += direction.normalized() * (700.0 / zoom) * dt;
        }
    }

    // Считывает управление двигателями
    sim::ControlState read_controls() const {
        sim::ControlState result;
        if (!simulation_state.active_spacecraft().alive()
            || simulation_state.active_spacecraft().docked()) return result;
        result.central_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::W);
        result.left_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::Q);
        result.right_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::E);
        result.retro_engine = sf::Keyboard::isKeyPressed(sf::Keyboard::S);
        result.gimbal_left = sf::Keyboard::isKeyPressed(sf::Keyboard::A);
        result.gimbal_right = sf::Keyboard::isKeyPressed(sf::Keyboard::D);
        return result;
    }

    // Обрабатывает события SFML
    void process_events() {
        sf::Event event{};

        // Интерфейс обрабатывает клик раньше игрового мира
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window.close();
            if (event.type == sf::Event::Resized) {
                window.setView(sf::View(sf::FloatRect(0.0f, 0.0f,
                    static_cast<float>(event.size.width), static_cast<float>(event.size.height))));
            }
            if (event.type == sf::Event::KeyPressed) handle_key(event.key.code);
            if (event.type == sf::Event::MouseWheelScrolled) {
                const bool fast_zoom = sf::Keyboard::isKeyPressed(sf::Keyboard::LControl)
                    || sf::Keyboard::isKeyPressed(sf::Keyboard::RControl);
                const double zoom_base = fast_zoom ? 10.0 : 1.7;

                apply_zoom_at_screen_point(
                    std::pow(zoom_base, event.mouseWheelScroll.delta),
                    {event.mouseWheelScroll.x, event.mouseWheelScroll.y}
                );
            }
            if (event.type == sf::Event::MouseButtonPressed
                && event.mouseButton.button == sf::Mouse::Left) {
                // Панель и РЛС имеют приоритет над выбором в мире
                const sf::Vector2i point(event.mouseButton.x, event.mouseButton.y);
                if (handle_route_preview_panel_click(point)) {
                    continue;
                }

                if (strategic_map_visible()) {
                    handle_strategic_map_click(point);
                } else if (!handle_missile_panel_click(point) && !handle_radar_click(point)) {
                    const auto result = simulation_state.select_target(
                        screen_to_world(point),
                        std::max(5.0, 18.0 / zoom)
                    );
                    if (result.status == sim::TargetSelectionStatus::OutOfRange) {
                        show_status("Цель вне дальности: " + fixed(result.distance / 1000.0, 2) + " км");
                    }
                }
            }
            if (event.type == sf::Event::MouseButtonPressed
                && event.mouseButton.button == sf::Mouse::Right) {
                // Правая кнопка переводит камеру в свободный режим
                dragging_camera = true;
                last_mouse_position = {event.mouseButton.x, event.mouseButton.y};
                if (!strategic_map_visible()) {
                    camera.enter_free_mode();
                }
            }
            if (event.type == sf::Event::MouseButtonReleased
                && event.mouseButton.button == sf::Mouse::Right) dragging_camera = false;
            if (event.type == sf::Event::MouseMoved && dragging_camera) {
                const sf::Vector2i current(event.mouseMove.x, event.mouseMove.y);
                const sf::Vector2i delta = current - last_mouse_position;
                camera.position.x -= delta.x / zoom;
                camera.position.y += delta.y / zoom;
                last_mouse_position = current;
            }
        }
    }

    bool route_preview_active() const {
        return !pending_routes.empty();
    }

    sf::FloatRect route_preview_panel_bounds() const {
        const float scale = ui_scale();
        const float width = 520.0f * scale;
        const float height = (78.0f + 58.0f * pending_routes.size()) * scale;

        return {
            window.getSize().x - width - 14.0f * scale,
            86.0f * scale,
            width,
            height
        };
    }

    bool handle_route_preview_panel_click(sf::Vector2i mouse) {
        if (!route_preview_active()) {
            return false;
        }

        const sf::FloatRect bounds = route_preview_panel_bounds();
        const sf::Vector2f point(
            static_cast<float>(mouse.x),
            static_cast<float>(mouse.y)
        );

        if (!bounds.contains(point)) {
            return false;
        }

        const float first_row = bounds.top + 54.0f * ui_scale();
        const int row = static_cast<int>(
            (point.y - first_row) / (58.0f * ui_scale())
        );

        if (row >= 0 && static_cast<std::size_t>(row) < pending_routes.size()) {
            select_pending_route(static_cast<std::size_t>(row));
        }

        return true;
    }

    void clear_route_preview() {
        pending_routes.clear();
        selected_pending_route = 0;
        pending_target_beacon.reset();
    }

    void select_pending_route(std::size_t index) {
        if (pending_routes.empty()) {
            return;
        }

        selected_pending_route = std::min(index, pending_routes.size() - 1);
        show_status("Маршрут " + std::to_string(selected_pending_route + 1)
            + " выбран, Enter — запуск");
    }

    void confirm_pending_route() {
        if (pending_routes.empty() || selected_pending_route >= pending_routes.size()) {
            return;
        }

        const sim::WarpCommandResult result = simulation_state.start_warp_route(
            pending_routes[selected_pending_route]
        );

        if (!result.success) {
            show_status(result.error);
            return;
        }

        clear_route_preview();
        show_status("Варп-прыжок подтверждён");
    }

    bool handle_route_preview_key(sf::Keyboard::Key key) {
        if (!route_preview_active()) {
            return false;
        }

        if (key == sf::Keyboard::Escape) {
            clear_route_preview();
            show_status("Маршрут отменён");
            return true;
        }

        if (key == sf::Keyboard::Enter) {
            confirm_pending_route();
            return true;
        }

        if (key == sf::Keyboard::Num1) {
            select_pending_route(0);
            return true;
        }

        if (key == sf::Keyboard::Num2) {
            select_pending_route(1);
            return true;
        }

        if (key == sf::Keyboard::Num3) {
            select_pending_route(2);
            return true;
        }

        if (key == sf::Keyboard::Up && selected_pending_route > 0) {
            select_pending_route(selected_pending_route - 1);
            return true;
        }

        if (key == sf::Keyboard::Down && selected_pending_route + 1 < pending_routes.size()) {
            select_pending_route(selected_pending_route + 1);
            return true;
        }

        return false;
    }

    // Обрабатывает одноразовое нажатие клавиши
    void handle_key(sf::Keyboard::Key key) {
        if (handle_route_preview_key(key)) {
            return;
        }

        // Цифры выбирают оружие активного корабля
        if (key == sf::Keyboard::Escape) window.close();
        if (key == sf::Keyboard::Num1) simulation_state.set_selected_weapon(sim::WeaponType::StandardMissile);
        if (key == sf::Keyboard::Num2) simulation_state.set_selected_weapon(sim::WeaponType::HomingMissile);
        if (key == sf::Keyboard::Num3) simulation_state.set_selected_weapon(sim::WeaponType::Railgun);

        // Запятая и точка меняют ускорение времени
        if (key == sf::Keyboard::Comma || key == sf::Keyboard::Subtract) {
            if (time_warp_index > 0) {
                time_warp_index--;
            }

            show_status("Warp: " + fixed(time_warp_values[time_warp_index], 2) + "x");
        }

        if (key == sf::Keyboard::Period || key == sf::Keyboard::Add) {
            if (time_warp_index + 1 < time_warp_values.size()) {
                time_warp_index++;
            }

            show_status("Warp: " + fixed(time_warp_values[time_warp_index], 2) + "x");
        }

        // Space запускает выбранное оружие
        if (key == sf::Keyboard::Space && !paused) {
            const sim::FireResult result = simulation_state.try_fire(simulation_state.selected_weapon());
            if (!result.success) show_status(result.error);
            if (result.missile_id) {
                missile_panel_hidden = false;
            }
        }
        // Tab меняет управляемый корабль и объект камеры
        if (key == sf::Keyboard::Tab) {
            const bool map_was_visible = strategic_map_visible();
            const StrategicMapLevel previous_level = strategic_map_level;

            clear_route_preview();
            simulation_state.cycle_active_spacecraft();
            observed_active_system_id = simulation_state.active_star_system_id_value();

            if (map_was_visible) {
                sync_strategic_map_to_active_ship(previous_level);
            } else {
                follow_ship();
            }

            show_status(std::string("Активный корабль: ") + class_name(
                simulation_state.active_spacecraft().spacecraft_class));
        }
        // F включает захват дока или отстыковку
        if (key == sf::Keyboard::F) {
            const sim::DockingResult result = simulation_state.try_toggle_docking();
            if (!result.error.empty()) show_status(result.error);
            else if (result.success) show_status(result.docked
                ? "Стыковка выполнена" : "Отстыковка выполнена");
        }
        if (key == sf::Keyboard::O) {
            if (simulation_state.station().current_system_id
                == simulation_state.active_star_system_id_value()) {
                camera.follow_station(simulation_state.station().structural_origin());
                show_status("Камера: СТАНЦИЯ");
            } else {
                show_status("Станция находится в другой звёздной системе");
            }
        }

        if (key == sf::Keyboard::Home) return_to_ship();
        if (key == sf::Keyboard::V) toggle_solar_map();
        if (key == sf::Keyboard::B) toggle_interstellar_map();
        if (key == sf::Keyboard::C) {
            if (camera.mode == CameraMode::FollowShip) camera.enter_free_mode();
            else follow_ship();
        }
        if (key == sf::Keyboard::P) paused = !paused;
        if (key == sf::Keyboard::F1) diagnostics_visible = !diagnostics_visible;
        if (key == sf::Keyboard::H) help_visible = !help_visible;
        if (key == sf::Keyboard::M) missile_panel_hidden = !missile_panel_hidden;
        if (key == sf::Keyboard::G) simulation_state.toggle_pan_gravity();
        if (key == sf::Keyboard::K) {
            simulation_state.toggle_stationkeeping();
            show_status(simulation_state.stationkeeping_enabled()
                ? "Stationkeeping включён"
                : "Stationkeeping отключён");
        }
        // R повторяет seed, а N создает новый вариант сцены
        if (key == sf::Keyboard::R || key == sf::Keyboard::N) {
            const std::uint32_t seed = key == sf::Keyboard::R
                ? simulation_state.seed() : std::random_device{}();
            clear_route_preview();
            simulation_state.reset(seed);
            observed_active_system_id = simulation_state.active_star_system_id_value();
            particles.clear();
            follow_ship();
            show_status("Сцена создана, seed " + std::to_string(seed));
        }
    }

    // Показывает временное сообщение
    void show_status(const std::string& text) {
        status_message = text;
        status_timer = 2.8;
    }

    // Рисует UTF-8 текст
    void draw_text(const std::string& text, float x, float y, float size,
                  sf::Color color = sf::Color(210, 220, 235)) {
        if (!font_loaded) return;
        sf::Text drawable;
        drawable.setFont(font);
        drawable.setString(utf8(text));
        drawable.setCharacterSize(static_cast<unsigned>(size));
        drawable.setFillColor(color);
        drawable.setPosition(x, y);
        window.draw(drawable);
    }

    // Рисует панель интерфейса
    void draw_panel(float x, float y, float width, float height, sf::Color color) {
        sf::RectangleShape panel({width, height});
        panel.setPosition(x, y);
        panel.setFillColor(color);
        panel.setOutlineThickness(1.0f);
        panel.setOutlineColor(sf::Color(60, 105, 135, 190));
        window.draw(panel);
    }

    // Рисует один кадр
    void render() {
        // Сначала рисуем мир от дальних объектов к ближним
        window.clear(sf::Color(4, 7, 16));
        draw_stars();

        const bool show_strategic_map = strategic_map_visible();
        const bool solar_local = active_system_is_solar();

        if (show_strategic_map) {
            draw_strategic_map();
        } else {
            draw_celestial_bodies();
            if (solar_local) {
                draw_saturn_local_details();
            }
            if (tactical_beacons_visible()) {
                draw_navigation_beacons();
            }
        }

        if (!show_strategic_map) {
            if (simulation_state.station().current_system_id
                == simulation_state.active_star_system_id_value()) {
                draw_station();
            }

            draw_asteroids();
            draw_missiles();
            draw_projectiles();
            draw_effect_particles();
            draw_warp_effects();
            draw_spacecrafts();
            draw_lock_range();
        }

        if (diagnostics_visible && !show_strategic_map) {
            draw_debug_world_overlay();
        }
        // Интерфейс всегда остается поверх игрового мира
        if (!show_strategic_map) {
            draw_radar();
        }
        draw_hud();
        draw_missile_panel();
        draw_route_preview_panel();
        window.display();
    }

    // Рисует звездный фон
    void draw_stars() {
        const sf::Vector2u size = window.getSize();
        for (const auto& star : stars) {
            sf::CircleShape shape(star.brightness > 0.8f ? 1.15f : 0.65f);
            shape.setPosition(star.x * size.x, star.y * size.y);
            const sf::Uint8 light = static_cast<sf::Uint8>(120 + star.brightness * 135);
            shape.setFillColor(sf::Color(light, light, std::min(255, light + 12)));
            window.draw(shape);
        }
    }

    // Рисует только локальные детали Сатурна: кольцо A и орбиту Пана
    void draw_saturn_local_details() {
        const sim::StarSystem& system = simulation_state.active_star_system();
        const auto saturn = std::find_if(
            system.celestial_bodies.begin(),
            system.celestial_bodies.end(),
            [](const sim::CelestialBody& body) {
                return body.name == "Saturn";
            }
        );

        if (saturn == system.celestial_bodies.end()) {
            return;
        }

        const sf::Vector2f center = world_to_screen(saturn->body.position);
        const float radius = static_cast<float>((sim::constants::a_ring_inner_radius
            + sim::constants::a_ring_outer_radius) * 0.5 * zoom);
        const float thickness = static_cast<float>((sim::constants::a_ring_outer_radius
            - sim::constants::a_ring_inner_radius) * 0.5 * zoom);
        if (radius > 8.0f && radius < 12'000.0f) {
            sf::CircleShape ring(radius, 256);
            ring.setOrigin(radius, radius);
            ring.setPosition(center);
            ring.setFillColor(sf::Color::Transparent);
            ring.setOutlineThickness(std::max(1.0f, thickness));
            ring.setOutlineColor(sf::Color(145, 134, 112, 100));
            window.draw(ring);
        }

        const float pan_orbit_radius = static_cast<float>(
            sim::constants::pan_orbital_radius * zoom
        );

        if (pan_orbit_radius > 8.0f && pan_orbit_radius < 12'000.0f) {
            sf::CircleShape orbit(pan_orbit_radius, 320);
            orbit.setOrigin(pan_orbit_radius, pan_orbit_radius);
            orbit.setPosition(center);
            orbit.setFillColor(sf::Color::Transparent);
            orbit.setOutlineThickness(1.0f);
            orbit.setOutlineColor(sf::Color(95, 150, 195, 95));
            window.draw(orbit);
        }
    }

    // Переводит цвет симуляции в цвет SFML
    sf::Color body_color(const sim::RgbColor& color, sf::Uint8 alpha = 255) const {
        return sf::Color(color.red, color.green, color.blue, alpha);
    }

    bool route_contains_beacon(const sim::Route& route, std::uint32_t beacon_id) const {
        return std::find(route.beacon_ids.begin(), route.beacon_ids.end(), beacon_id)
            != route.beacon_ids.end();
    }

    bool beacon_in_selected_route(std::uint32_t beacon_id) const {
        if (route_preview_active() && selected_pending_route < pending_routes.size()) {
            return route_contains_beacon(pending_routes[selected_pending_route], beacon_id);
        }

        if (const sim::Route* route = simulation_state.active_route()) {
            return route_contains_beacon(*route, beacon_id);
        }

        return false;
    }

    bool beacon_in_any_preview_route(std::uint32_t beacon_id) const {
        for (const sim::Route& route : pending_routes) {
            if (route_contains_beacon(route, beacon_id)) {
                return true;
            }
        }

        return false;
    }

    bool beacon_near_active_ship(const sim::NavigationBeacon& beacon) const {
        const sim::Spacecraft& ship = simulation_state.active_spacecraft();
        const double range = std::max(beacon.activation_radius, beacon.safe_exit_radius * 4.0);
        return (beacon.body.position - ship.body.position).length_squared() <= range * range;
    }

    int body_label_priority(const sim::CelestialBody& body) const {
        if (body.type == sim::CelestialBodyType::Star) {
            return 100;
        }

        if (body.type == sim::CelestialBodyType::Planet) {
            return 80;
        }

        if (body.type == sim::CelestialBodyType::Satellite) {
            return 35;
        }

        return 20;
    }

    int beacon_label_priority(const sim::NavigationBeacon& beacon) const {
        if (pending_target_beacon && *pending_target_beacon == beacon.id) {
            return 130;
        }

        if (beacon_in_selected_route(beacon.id)) {
            return 115;
        }

        if (beacon_in_any_preview_route(beacon.id)) {
            return 95;
        }

        if (beacon_near_active_ship(beacon)) {
            return 85;
        }

        return 55;
    }

    bool should_draw_body_label(const sim::CelestialBody& body, float screen_radius) const {
        if (body.type == sim::CelestialBodyType::Star) {
            return true;
        }

        if (body.type == sim::CelestialBodyType::Planet) {
            return screen_radius >= 1.5f || zoom >= 5.0e-11;
        }

        if (body.type == sim::CelestialBodyType::Satellite) {
            return screen_radius >= 1.5f || zoom >= 1.0e-8;
        }

        return false;
    }

    bool should_draw_beacon_label(
        const sim::NavigationBeacon& beacon,
        const sf::Vector2f& screen_position
    ) const {
        const sf::Vector2u size = window.getSize();
        const float margin = 160.0f * ui_scale();

        if (screen_position.x < -margin || screen_position.y < -margin
            || screen_position.x > size.x + margin || screen_position.y > size.y + margin) {
            return false;
        }

        if (is_interstellar_beacon(beacon)
            && strategic_map_level == StrategicMapLevel::StarSystem) {
            return true;
        }

        if (pending_target_beacon && *pending_target_beacon == beacon.id) {
            return true;
        }

        if (beacon_in_selected_route(beacon.id)
            || beacon_in_any_preview_route(beacon.id)
            || beacon_near_active_ship(beacon)) {
            return true;
        }

        const double activation_screen_radius = beacon.activation_radius * zoom;
        return activation_screen_radius >= 10.0 || zoom >= 1.0e-9;
    }

    sf::FloatRect label_bounds(const LabelCandidate& candidate) const {
        const float width = std::max(
            36.0f,
            static_cast<float>(candidate.text.size()) * candidate.size * 0.54f
        );
        const float height = candidate.size * 1.35f;

        return {
            candidate.position.x,
            candidate.position.y - candidate.size * 0.15f,
            width,
            height
        };
    }

    void add_label_candidate(
        std::vector<LabelCandidate>& labels,
        const std::string& text,
        sf::Vector2f position,
        float size,
        sf::Color color,
        int priority
    ) const {
        if (text.empty()) {
            return;
        }

        labels.push_back({text, position, size, color, priority});
    }

    void draw_label_candidates(std::vector<LabelCandidate>& labels) {
        std::stable_sort(
            labels.begin(),
            labels.end(),
            [](const LabelCandidate& left, const LabelCandidate& right) {
                return left.priority > right.priority;
            }
        );

        std::vector<sf::FloatRect> used_bounds;
        const float padding = 7.0f * ui_scale();

        for (const LabelCandidate& label : labels) {
            sf::FloatRect bounds = label_bounds(label);
            bool blocked = false;

            for (const sf::FloatRect& used : used_bounds) {
                const sf::FloatRect expanded(
                    used.left - padding,
                    used.top - padding,
                    used.width + padding * 2.0f,
                    used.height + padding * 2.0f
                );

                if (expanded.intersects(bounds)) {
                    blocked = true;
                    break;
                }
            }

            if (blocked) {
                continue;
            }

            used_bounds.push_back(bounds);
            draw_text(label.text, label.position.x, label.position.y, label.size, label.color);
        }
    }

    // Рисует пояс астероидов как область вокруг родительского тела
    void draw_asteroid_belt(const sim::StarSystem& system, const sim::CelestialBody& belt) {
        if (!belt.parent_body_id || belt.orbit.semi_major_axis <= 0.0) {
            return;
        }

        const sim::CelestialBody* parent = sim::find_celestial_body(
            system,
            *belt.parent_body_id
        );

        if (!parent) {
            return;
        }

        const double half_width = std::max(0.0, belt.radius);
        const double middle_radius = belt.orbit.semi_major_axis;
        const double inner_radius = std::max(0.0, middle_radius - half_width);
        const double outer_radius = middle_radius + half_width;
        const float middle_screen_radius = static_cast<float>(middle_radius * zoom);
        const float inner_screen_radius = static_cast<float>(inner_radius * zoom);
        const float outer_screen_radius = static_cast<float>(outer_radius * zoom);

        if (middle_screen_radius < 3.0f || middle_screen_radius > 25'000.0f) {
            return;
        }

        const sf::Vector2f center = world_to_screen(parent->body.position);
        const std::size_t segments = 256;
        sf::VertexArray area(sf::TriangleStrip, (segments + 1) * 2);
        const sf::Color area_color = body_color(belt.color, 34);

        for (std::size_t index = 0; index <= segments; index++) {
            const double angle = 2.0 * sim::constants::pi
                * static_cast<double>(index) / static_cast<double>(segments);
            const float direction_x = static_cast<float>(std::cos(angle));
            const float direction_y = static_cast<float>(std::sin(angle));

            area[index * 2] = sf::Vertex(
                {center.x + direction_x * outer_screen_radius,
                 center.y + direction_y * outer_screen_radius},
                area_color
            );
            area[index * 2 + 1] = sf::Vertex(
                {center.x + direction_x * inner_screen_radius,
                 center.y + direction_y * inner_screen_radius},
                area_color
            );
        }

        window.draw(area);

        const auto draw_edge = [&](double radius, sf::Uint8 alpha) {
            const float screen_radius = static_cast<float>(radius * zoom);

            if (screen_radius < 3.0f || screen_radius > 25'000.0f) {
                return;
            }

            sf::CircleShape edge(screen_radius, 256);

            edge.setOrigin(screen_radius, screen_radius);
            edge.setPosition(center);
            edge.setFillColor(sf::Color::Transparent);
            edge.setOutlineThickness(1.0f);
            edge.setOutlineColor(body_color(belt.color, alpha));
            window.draw(edge);
        };

        draw_edge(inner_radius, 70);
        draw_edge(outer_radius, 70);

        if (middle_screen_radius > 80.0f) {
            draw_text(
                "Asteroid belt",
                center.x + middle_screen_radius + 6.0f,
                center.y - 12.0f,
                10.0f * ui_scale(),
                body_color(belt.color, 150)
            );
        }
    }

    // Рисует реальные небесные тела в обычном режиме камеры
    void draw_celestial_bodies() {
        const sim::StarSystem& system = simulation_state.active_star_system();
        const sf::Vector2u size = window.getSize();
        std::vector<LabelCandidate> labels;

        for (const sim::CelestialBody& body : system.celestial_bodies) {
            if (body.type == sim::CelestialBodyType::AsteroidBelt) {
                draw_asteroid_belt(system, body);
            } else if (body.name != "Pan") {
                draw_body_orbit(system, body);
            }
        }

        for (const sim::CelestialBody& body : system.celestial_bodies) {
            if (body.type == sim::CelestialBodyType::AsteroidBelt) {
                continue;
            }

            const sf::Vector2f center = world_to_screen(body.body.position);
            const float cull_margin = 120.0f * ui_scale();

            if (center.x < -cull_margin || center.y < -cull_margin
                || center.x > size.x + cull_margin || center.y > size.y + cull_margin) {
                continue;
            }

            const bool star = body.type == sim::CelestialBodyType::Star;
            const bool planet = body.type == sim::CelestialBodyType::Planet;
            const float physical_radius = static_cast<float>(body.radius * zoom);
            const float minimum_radius = star ? 9.0f : planet ? 5.0f : 3.5f;
            const float maximum_radius = star ? 30.0f : planet ? 16.0f : 9.0f;
            const float marker_radius = std::max(
                minimum_radius * ui_scale(),
                std::min(physical_radius, maximum_radius * ui_scale())
            );

            sf::CircleShape marker(marker_radius, 48);

            marker.setOrigin(marker_radius, marker_radius);
            marker.setPosition(center);
            marker.setFillColor(body_color(body.color, star ? 245 : 215));
            marker.setOutlineThickness(1.0f);
            marker.setOutlineColor(body_color(body.color, 245));
            window.draw(marker);

            if (physical_radius < 1.5f) {
                const float cross = std::max(4.0f, marker_radius * 0.75f);
                const sf::Vertex horizontal[]{
                    sf::Vertex({center.x - cross, center.y}, body_color(body.color, 180)),
                    sf::Vertex({center.x + cross, center.y}, body_color(body.color, 180))
                };
                const sf::Vertex vertical[]{
                    sf::Vertex({center.x, center.y - cross}, body_color(body.color, 180)),
                    sf::Vertex({center.x, center.y + cross}, body_color(body.color, 180))
                };

                window.draw(horizontal, 2, sf::Lines);
                window.draw(vertical, 2, sf::Lines);
            }

            if (should_draw_body_label(body, physical_radius)) {
                add_label_candidate(
                    labels,
                    body.name,
                    {center.x + marker_radius + 5.0f, center.y - marker_radius - 2.0f},
                    (planet || star ? 12.0f : 10.0f) * ui_scale(),
                    body_color(body.color),
                    body_label_priority(body)
                );
            }
        }

        draw_label_candidates(labels);
    }

    // Рисует эллиптическую орбиту небесного тела
    void draw_body_orbit(const sim::StarSystem& system, const sim::CelestialBody& body) {
        if (!body.parent_body_id || body.orbit.semi_major_axis <= 0.0) {
            return;
        }

        const sim::CelestialBody* parent = sim::find_celestial_body(
            system,
            *body.parent_body_id
        );

        if (!parent) {
            return;
        }

        const double orbit_screen_radius = body.orbit.semi_major_axis * zoom;

        if (orbit_screen_radius < 2.0 || orbit_screen_radius > 20'000.0) {
            return;
        }

        std::array<sf::Vertex, 129> vertices{};

        for (std::size_t index = 0; index < vertices.size(); index++) {
            const double eccentric_anomaly = 2.0 * sim::constants::pi
                * static_cast<double>(index) / static_cast<double>(vertices.size() - 1);
            const double local_x = body.orbit.semi_major_axis
                * (std::cos(eccentric_anomaly) - body.orbit.eccentricity);
            const double local_y = body.orbit.semi_major_axis
                * std::sqrt(1.0 - body.orbit.eccentricity * body.orbit.eccentricity)
                * std::sin(eccentric_anomaly);
            const sim::Vec2 point = parent->body.position
                + sim::rotated({local_x, local_y}, body.orbit.argument_of_periapsis);

            vertices[index] = sf::Vertex(
                world_to_screen(point),
                sf::Color(70, 120, 165, 85)
            );
        }

        window.draw(vertices.data(), vertices.size(), sf::LineStrip);
    }

    bool route_has_edge(
        const sim::Route& route,
        std::uint32_t from_beacon_id,
        std::uint32_t to_beacon_id
    ) const {
        for (std::size_t index = 1; index < route.beacon_ids.size(); index++) {
            if (route.beacon_ids[index - 1] == from_beacon_id
                && route.beacon_ids[index] == to_beacon_id) {
                return true;
            }
        }

        return false;
    }

    std::string beacon_short_name(std::uint32_t beacon_id) const {
        const sim::NavigationBeacon* beacon = simulation_state.find_beacon(beacon_id);

        if (!beacon) {
            return "?";
        }

        const std::size_t colon = beacon->name.find(':');
        const std::string base = colon == std::string::npos
            ? beacon->name
            : beacon->name.substr(0, colon);

        if (!is_interstellar_beacon(*beacon)) {
            return base;
        }

        if (base == "Solar System") {
            return "Solar gateway";
        }

        if (base == "Andromeda Gateway") {
            return "Andromeda gateway";
        }

        return base + " gateway";
    }

    std::string route_path_text(const sim::Route& route) const {
        std::string result;

        for (std::size_t index = 0; index < route.beacon_ids.size(); index++) {
            if (index > 0) {
                result += " > ";
            }

            result += beacon_short_name(route.beacon_ids[index]);
        }

        return result;
    }

    std::string route_kind_text(const sim::Route& route) const {
        if (route.total_risk >= 0.65) {
            return "Fast and risky";
        }

        if (route.total_risk <= 0.18) {
            return "Safe";
        }

        return "Balanced";
    }

    sf::Vector2f interstellar_to_screen(const sim::Vec2& point) const {
        const sf::Vector2f center = screen_center();
        return {
            center.x + static_cast<float>((point.x - camera.position.x) * zoom),
            center.y - static_cast<float>((point.y - camera.position.y) * zoom)
        };
    }

    sim::Vec2 screen_to_interstellar(sf::Vector2i point) const {
        const sf::Vector2f center = screen_center();
        return {
            camera.position.x + (point.x - center.x) / zoom,
            camera.position.y - (point.y - center.y) / zoom
        };
    }

    const sim::NavigationBeacon* interstellar_beacon_for_system(
        const sim::StarSystem& system
    ) const {
        for (const sim::NavigationBeacon& beacon : system.navigation_beacons) {
            if (is_interstellar_beacon(beacon)) {
                return &beacon;
            }
        }

        return nullptr;
    }

    bool route_has_undirected_edge(
        const sim::Route& route,
        std::uint32_t first_beacon_id,
        std::uint32_t second_beacon_id
    ) const {
        return route_has_edge(route, first_beacon_id, second_beacon_id)
            || route_has_edge(route, second_beacon_id, first_beacon_id);
    }

    void draw_strategic_map() {
        if (strategic_map_level == StrategicMapLevel::Universe) {
            draw_universe_map();
            return;
        }

        if (strategic_map_level == StrategicMapLevel::Galaxy) {
            draw_interstellar_map();
            return;
        }

        draw_solar_system_map();
    }

    void draw_universe_map() {
        const sim::RouteGraph& graph = simulation_state.route_graph();
        const sim::Route* route = simulation_state.active_route();

        for (const sim::RouteEdge& edge : graph.edges()) {
            if (edge.type != sim::RouteEdgeType::Intergalactic
                || edge.from_node_id > edge.to_node_id) {
                continue;
            }

            const sim::RouteNode* from_node = graph.find_node(edge.from_node_id);
            const sim::RouteNode* to_node = graph.find_node(edge.to_node_id);

            if (!from_node || !to_node) {
                continue;
            }

            const sim::Galaxy* from_galaxy = simulation_state.find_galaxy_for_beacon(
                from_node->beacon_id
            );
            const sim::Galaxy* to_galaxy = simulation_state.find_galaxy_for_beacon(
                to_node->beacon_id
            );

            if (!from_galaxy || !to_galaxy || from_galaxy->id == to_galaxy->id) {
                continue;
            }

            sf::Color color(65, 135, 220, 90);

            if (route_preview_active()) {
                for (std::size_t index = 0; index < pending_routes.size(); index++) {
                    if (!route_has_undirected_edge(
                        pending_routes[index],
                        from_node->beacon_id,
                        to_node->beacon_id
                    )) {
                        continue;
                    }

                    color = index == selected_pending_route
                        ? sf::Color(100, 245, 255, 220)
                        : sf::Color(100, 190, 235, 130);
                    break;
                }
            } else if (route && route_has_undirected_edge(
                *route,
                from_node->beacon_id,
                to_node->beacon_id
            )) {
                color = sf::Color(90, 235, 255, 190);
            }

            const sf::Vector2f from = interstellar_to_screen(from_galaxy->universe_position_ly);
            const sf::Vector2f to = interstellar_to_screen(to_galaxy->universe_position_ly);
            const sf::Vertex line[]{sf::Vertex(from, color), sf::Vertex(to, color)};

            window.draw(line, 2, sf::Lines, sf::BlendAdd);

            const sf::Vector2f middle{(from.x + to.x) * 0.5f, (from.y + to.y) * 0.5f};
            draw_text(
                fixed(edge.distance_light_years / 1.0e6, 2) + " Mly",
                middle.x + 8.0f,
                middle.y - 16.0f,
                10.0f * ui_scale(),
                sf::Color(130, 220, 255, 185)
            );
        }

        std::vector<LabelCandidate> labels;

        for (const sim::Galaxy& galaxy : simulation_state.universe().galaxies) {
            const sf::Vector2f center = interstellar_to_screen(galaxy.universe_position_ly);
            const bool active = simulation_state.find_galaxy_for_system(
                simulation_state.active_star_system_id_value()
            ) == &galaxy;
            const float radius = (active ? 12.0f : 10.0f) * ui_scale();
            sf::CircleShape marker(radius, 48);

            marker.setOrigin(radius, radius);
            marker.setPosition(center);
            marker.setFillColor(active ? sf::Color(120, 255, 170, 230)
                                       : sf::Color(160, 185, 255, 210));
            marker.setOutlineThickness(1.5f);
            marker.setOutlineColor(active ? sf::Color(170, 255, 200)
                                          : sf::Color(200, 215, 255));
            window.draw(marker, sf::BlendAdd);

            add_label_candidate(
                labels,
                galaxy.name,
                {center.x + radius + 7.0f, center.y - radius - 4.0f},
                13.0f * ui_scale(),
                active ? sf::Color(155, 255, 190) : sf::Color(185, 205, 255),
                active ? 130 : 100
            );
        }

        draw_label_candidates(labels);
    }

    void draw_interstellar_map() {
        if (simulation_state.universe().galaxies.empty()) {
            return;
        }

        const sim::Galaxy* selected_galaxy = strategic_galaxy();

        if (!selected_galaxy) {
            return;
        }

        const sim::Galaxy& galaxy = *selected_galaxy;
        const sim::RouteGraph& graph = simulation_state.route_graph();
        const sim::Route* route = simulation_state.active_route();

        for (const sim::RouteEdge& edge : graph.edges()) {
            if (edge.type != sim::RouteEdgeType::Interstellar
                || edge.from_node_id > edge.to_node_id) {
                continue;
            }

            const sim::RouteNode* from_node = graph.find_node(edge.from_node_id);
            const sim::RouteNode* to_node = graph.find_node(edge.to_node_id);

            if (!from_node || !to_node) {
                continue;
            }

            const sim::StarSystem* from_system = simulation_state.find_star_system_for_beacon(
                from_node->beacon_id
            );
            const sim::StarSystem* to_system = simulation_state.find_star_system_for_beacon(
                to_node->beacon_id
            );

            const sim::Galaxy* from_galaxy = simulation_state.find_galaxy_for_system(
                from_system ? from_system->id : 0
            );
            const sim::Galaxy* to_galaxy = simulation_state.find_galaxy_for_system(
                to_system ? to_system->id : 0
            );

            if (!from_system || !to_system || from_system->id == to_system->id
                || from_galaxy != &galaxy || to_galaxy != &galaxy) {
                continue;
            }

            sf::Color color(70, 150, 220, 80);

            if (route_preview_active()) {
                bool alternative = false;

                for (std::size_t index = 0; index < pending_routes.size(); index++) {
                    if (!route_has_undirected_edge(
                        pending_routes[index],
                        from_node->beacon_id,
                        to_node->beacon_id
                    )) {
                        continue;
                    }

                    if (index == selected_pending_route) {
                        const sf::Uint8 alpha = static_cast<sf::Uint8>(
                            180 + 60 * (0.5 + 0.5 * std::sin(visual_time * 5.0))
                        );
                        color = sf::Color(95, 245, 255, alpha);
                        alternative = false;
                        break;
                    }

                    alternative = true;
                }

                if (alternative) {
                    color = sf::Color(95, 190, 235, 120);
                }
            } else if (route && route_has_undirected_edge(
                *route,
                from_node->beacon_id,
                to_node->beacon_id
            )) {
                color = sf::Color(80, 235, 255, 190);
            }

            const sf::Vector2f from = interstellar_to_screen(from_system->interstellar_position_ly);
            const sf::Vector2f to = interstellar_to_screen(to_system->interstellar_position_ly);
            const sf::Vertex line[]{sf::Vertex(from, color), sf::Vertex(to, color)};

            window.draw(line, 2, sf::Lines, sf::BlendAdd);

            const sf::Vector2f middle{(from.x + to.x) * 0.5f, (from.y + to.y) * 0.5f};
            draw_text(
                fixed(edge.distance_light_years, 1) + " ly",
                middle.x + 6.0f,
                middle.y - 16.0f,
                10.0f * ui_scale(),
                sf::Color(130, 220, 255, 185)
            );
        }

        std::vector<LabelCandidate> labels;

        for (const sim::StarSystem& system : galaxy.star_systems) {
            const sf::Vector2f center = interstellar_to_screen(system.interstellar_position_ly);
            const bool active = system.id == simulation_state.active_star_system_id_value();
            const float radius = (active ? 9.0f : 7.0f) * ui_scale();

            sf::CircleShape marker(radius, 48);

            marker.setOrigin(radius, radius);
            marker.setPosition(center);
            marker.setFillColor(active ? sf::Color(120, 255, 170, 230)
                                       : sf::Color(235, 135, 95, 210));
            marker.setOutlineThickness(1.5f);
            marker.setOutlineColor(active ? sf::Color(170, 255, 200)
                                          : sf::Color(255, 185, 135));
            window.draw(marker, sf::BlendAdd);

            add_label_candidate(
                labels,
                system.name,
                {center.x + radius + 6.0f, center.y - radius - 4.0f},
                12.0f * ui_scale(),
                active ? sf::Color(155, 255, 190) : sf::Color(255, 175, 130),
                active ? 120 : 90
            );

            const sim::NavigationBeacon* beacon = interstellar_beacon_for_system(system);

            if (beacon && (beacon_in_selected_route(beacon->id)
                || beacon_in_any_preview_route(beacon->id)
                || (pending_target_beacon && *pending_target_beacon == beacon->id))) {
                add_label_candidate(
                    labels,
                    "interstellar beacon",
                    {center.x + radius + 6.0f, center.y + radius + 8.0f},
                    10.0f * ui_scale(),
                    sf::Color(120, 235, 255),
                    110
                );
            }
        }

        draw_label_candidates(labels);
    }

    // Рисует карту Солнечной системы, маяки и граф маршрутов
    void draw_solar_system_map() {
        const sim::StarSystem* map_system = strategic_system();

        if (!map_system) {
            return;
        }

        const sim::StarSystem& system = *map_system;
        const sim::RouteGraph& graph = simulation_state.route_graph();
        const sim::Route* route = simulation_state.active_route();
        std::vector<LabelCandidate> labels;

        for (const sim::CelestialBody& body : system.celestial_bodies) {
            if (body.type == sim::CelestialBodyType::AsteroidBelt) {
                draw_asteroid_belt(system, body);
            } else {
                draw_body_orbit(system, body);
            }
        }

        for (const sim::NavigationBeacon& beacon : system.navigation_beacons) {
            const sim::CelestialBody* parent = sim::find_celestial_body(
                system,
                beacon.parent_body_id
            );
            const bool interstellar = is_interstellar_beacon(beacon);

            if (!parent) {
                continue;
            }

            const float orbit_radius = static_cast<float>(
                (beacon.body.position - parent->body.position).length() * zoom
            );

            if (orbit_radius > 3.0f && orbit_radius < 20'000.0f) {
                sf::CircleShape orbit(orbit_radius, 160);
                const sf::Vector2f parent_screen = world_to_screen(parent->body.position);

                orbit.setOrigin(orbit_radius, orbit_radius);
                orbit.setPosition(parent_screen);
                orbit.setFillColor(sf::Color::Transparent);
                orbit.setOutlineThickness(1.0f);
                orbit.setOutlineColor(interstellar
                    ? sf::Color(70, 220, 255, 28)
                    : sf::Color(70, 220, 255, 55));
                window.draw(orbit);
            }

        }

        for (const sim::RouteEdge& edge : graph.edges()) {
            if (edge.from_node_id > edge.to_node_id) {
                continue;
            }

            const sim::RouteNode* from_node = graph.find_node(edge.from_node_id);
            const sim::RouteNode* to_node = graph.find_node(edge.to_node_id);

            if (!from_node || !to_node) {
                continue;
            }

            const sim::StarSystem* from_system = simulation_state.find_star_system_for_beacon(
                from_node->beacon_id
            );
            const sim::StarSystem* to_system = simulation_state.find_star_system_for_beacon(
                to_node->beacon_id
            );

            if (!from_system || !to_system
                || from_system->id != system.id || to_system->id != system.id) {
                continue;
            }

            const sim::NavigationBeacon* from_beacon = simulation_state.find_beacon(
                from_node->beacon_id
            );
            const sim::NavigationBeacon* to_beacon = simulation_state.find_beacon(
                to_node->beacon_id
            );

            if (!from_beacon || !to_beacon) {
                continue;
            }

            sf::Color color(65, 145, 205, 55);
            bool important_edge = false;

            if (route_preview_active()) {
                bool alternative = false;

                for (std::size_t index = 0; index < pending_routes.size(); index++) {
                    if (!route_has_undirected_edge(
                        pending_routes[index],
                        from_beacon->id,
                        to_beacon->id
                    )) {
                        continue;
                    }

                    if (index == selected_pending_route) {
                        const sf::Uint8 alpha = static_cast<sf::Uint8>(
                            175 + 65 * (0.5 + 0.5 * std::sin(visual_time * 5.0))
                        );
                        color = sf::Color(85, 245, 255, alpha);
                        important_edge = true;
                        alternative = false;
                        break;
                    }

                    alternative = true;
                }

                if (alternative) {
                    color = sf::Color(100, 190, 235, 105);
                    important_edge = true;
                }
            } else if (route && route_has_undirected_edge(
                *route,
                from_beacon->id,
                to_beacon->id
            )) {
                const sf::Uint8 alpha = static_cast<sf::Uint8>(
                    150 + 80 * (0.5 + 0.5 * std::sin(visual_time * 5.0))
                );
                color = sf::Color(80, 235, 255, alpha);
                important_edge = true;
            }

            const sf::Vector2f from_point = world_to_screen(from_beacon->body.position);
            const sf::Vector2f to_point = world_to_screen(to_beacon->body.position);
            const float margin = 180.0f * ui_scale();
            const sf::Vector2u window_size = window.getSize();
            const float left = std::min(from_point.x, to_point.x);
            const float right = std::max(from_point.x, to_point.x);
            const float top = std::min(from_point.y, to_point.y);
            const float bottom = std::max(from_point.y, to_point.y);

            if (!important_edge
                && (right < -margin || left > window_size.x + margin
                    || bottom < -margin || top > window_size.y + margin)) {
                continue;
            }

            const sf::Vertex line[]{
                sf::Vertex(from_point, color),
                sf::Vertex(to_point, color)
            };
            window.draw(line, 2, sf::Lines, sf::BlendAdd);
        }

        for (const sim::CelestialBody& body : system.celestial_bodies) {
            const sf::Vector2f center = world_to_screen(body.body.position);

            if (body.type == sim::CelestialBodyType::AsteroidBelt) {
                continue;
            }

            const float physical_radius = static_cast<float>(body.radius * zoom);
            const float marker_radius = std::max(
                body.type == sim::CelestialBodyType::Star ? 7.0f : 3.0f,
                std::min(physical_radius, body.type == sim::CelestialBodyType::Star ? 26.0f : 12.0f)
            );
            sf::CircleShape marker(marker_radius, 48);

            marker.setOrigin(marker_radius, marker_radius);
            marker.setPosition(center);
            marker.setFillColor(body_color(body.color));
            window.draw(marker);

            if (should_draw_body_label(body, physical_radius)) {
                add_label_candidate(
                    labels,
                    body.name,
                    {center.x + marker_radius + 4.0f, center.y - marker_radius - 3.0f},
                    11.0f * ui_scale(),
                    body_color(body.color),
                    body_label_priority(body)
                );
            }
        }

        for (const sim::NavigationBeacon& beacon : system.navigation_beacons) {
            const sf::Vector2f center = world_to_screen(beacon.body.position);
            const float radius = 5.0f * ui_scale();
            sf::CircleShape marker(radius, 24);

            marker.setOrigin(radius, radius);
            marker.setPosition(center);
            marker.setFillColor(sf::Color(40, 220, 255, 130));
            marker.setOutlineThickness(1.4f);
            marker.setOutlineColor(sf::Color(150, 245, 255, 230));
            window.draw(marker, sf::BlendAdd);

            if (should_draw_beacon_label(beacon, center)) {
                add_label_candidate(
                    labels,
                    beacon.name,
                    {center.x + radius + 4.0f, center.y + radius},
                    10.0f * ui_scale(),
                    sf::Color(145, 235, 255),
                    beacon_label_priority(beacon)
                );
            }
        }

        for (const sim::Spacecraft& ship : simulation_state.spacecrafts()) {
            if (ship.current_system_id != system.id
                || ship.id != simulation_state.active_spacecraft_id_value()) {
                continue;
            }

            const sf::Vector2f center = world_to_screen(ship.body.position);
            sf::CircleShape marker(4.0f * ui_scale(), 20);

            marker.setOrigin(marker.getRadius(), marker.getRadius());
            marker.setPosition(center);
            marker.setFillColor(ship.id == simulation_state.active_spacecraft_id_value()
                ? sf::Color(120, 255, 170)
                : sf::Color(100, 185, 255));
            window.draw(marker, sf::BlendAdd);
        }

        draw_label_candidates(labels);
    }

    // Рисует маяки как реальные навигационные объекты в локальном мире
    void draw_navigation_beacons() {
        const sim::StarSystem& system = simulation_state.active_star_system();
        const sf::Vector2u size = window.getSize();
        std::vector<LabelCandidate> labels;

        for (const sim::NavigationBeacon& beacon : system.navigation_beacons) {
            const sf::Vector2f center = world_to_screen(beacon.body.position);
            const float activation_radius = static_cast<float>(beacon.activation_radius * zoom);

            if (center.x < -80.0f || center.y < -80.0f
                || center.x > size.x + 80.0f || center.y > size.y + 80.0f) {
                continue;
            }

            if (activation_radius > 8.0f && activation_radius < 8'000.0f) {
                sf::CircleShape activation(activation_radius, 96);

                activation.setOrigin(activation_radius, activation_radius);
                activation.setPosition(center);
                activation.setFillColor(sf::Color(20, 170, 255, 14));
                activation.setOutlineThickness(1.0f);
                activation.setOutlineColor(sf::Color(80, 220, 255, 70));
                window.draw(activation, sf::BlendAdd);
            }

            const float marker_radius = std::max(7.0f, static_cast<float>(12.0 * ui_scale()));
            sf::ConvexShape marker(4);

            marker.setPoint(0, {center.x, center.y - marker_radius});
            marker.setPoint(1, {center.x + marker_radius, center.y});
            marker.setPoint(2, {center.x, center.y + marker_radius});
            marker.setPoint(3, {center.x - marker_radius, center.y});
            marker.setFillColor(sf::Color(20, 165, 215, 120));
            marker.setOutlineThickness(1.5f);
            marker.setOutlineColor(sf::Color(145, 245, 255, 230));
            window.draw(marker, sf::BlendAdd);

            if (should_draw_beacon_label(beacon, center)) {
                add_label_candidate(
                    labels,
                    beacon.name,
                    {center.x + marker_radius + 5.0f, center.y - marker_radius},
                    12.0f * ui_scale(),
                    sf::Color(145, 235, 255),
                    beacon_label_priority(beacon)
                );
            }
        }

        draw_label_candidates(labels);
    }

    // Обрабатывает выбор маяка на карте Солнечной системы
    bool handle_strategic_map_click(sf::Vector2i mouse) {
        if (strategic_map_level == StrategicMapLevel::StarSystem) {
            return handle_solar_map_click(mouse);
        }

        if (strategic_map_level == StrategicMapLevel::Galaxy) {
            return handle_interstellar_map_click(mouse);
        }

        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        const sim::Galaxy* best_galaxy = nullptr;
        float best_distance = 26.0f * ui_scale();

        for (const sim::Galaxy& galaxy : simulation_state.universe().galaxies) {
            const sf::Vector2f galaxy_point = interstellar_to_screen(galaxy.universe_position_ly);
            const float distance = std::hypot(galaxy_point.x - point.x, galaxy_point.y - point.y);

            if (distance <= best_distance) {
                best_galaxy = &galaxy;
                best_distance = distance;
            }
        }

        if (!best_galaxy) {
            show_status("Выберите галактику на карте вселенной");
            return true;
        }

        open_galaxy_map(best_galaxy->id);
        show_status("Галактика: ЛКМ по системе строит маршрут, колесо приближает внутрь");
        return true;
    }

    bool handle_solar_map_click(sf::Vector2i mouse) {
        const sim::StarSystem* map_system = strategic_system();

        if (!map_system) {
            return true;
        }

        const sim::StarSystem& system = *map_system;
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        const sim::NavigationBeacon* best = nullptr;
        float best_distance = 18.0f * ui_scale();

        for (const sim::NavigationBeacon& beacon : system.navigation_beacons) {
            const sf::Vector2f beacon_point = world_to_screen(beacon.body.position);
            const float distance = std::hypot(
                beacon_point.x - point.x,
                beacon_point.y - point.y
            );

            if (distance <= best_distance) {
                best = &beacon;
                best_distance = distance;
            }
        }

        if (!best) {
            show_status("Выберите маяк на карте");
            return true;
        }

        const sim::RoutePreviewResult result = simulation_state.preview_warp_routes_to_beacon(
            best->id,
            sim::RouteCostMode::Balanced
        );

        if (!result.success || result.routes.empty()) {
            show_status(result.error);
            clear_route_preview();
            return true;
        }

        pending_routes = result.routes;
        pending_target_beacon = best->id;
        selected_pending_route = 0;
        show_status("Построено маршрутов: " + std::to_string(pending_routes.size())
            + ". Enter — запуск, Esc — отмена");

        return true;
    }

    bool handle_interstellar_map_click(sf::Vector2i mouse) {
        if (simulation_state.universe().galaxies.empty()) {
            return true;
        }

        const sim::Galaxy* selected_galaxy = strategic_galaxy();

        if (!selected_galaxy) {
            return true;
        }

        const sim::Galaxy& galaxy = *selected_galaxy;
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        const sim::StarSystem* best_system = nullptr;
        float best_distance = 24.0f * ui_scale();

        for (const sim::StarSystem& system : galaxy.star_systems) {
            const sf::Vector2f system_point = interstellar_to_screen(
                system.interstellar_position_ly
            );
            const float distance = std::hypot(
                system_point.x - point.x,
                system_point.y - point.y
            );

            if (distance <= best_distance) {
                best_system = &system;
                best_distance = distance;
            }
        }

        if (!best_system) {
            show_status("Выберите систему на стратегической карте");
            return true;
        }

        const sim::NavigationBeacon* beacon = interstellar_beacon_for_system(*best_system);

        if (!beacon) {
            show_status("У системы нет межзвездного маяка");
            return true;
        }

        const sim::RoutePreviewResult result = simulation_state.preview_warp_routes_to_beacon(
            beacon->id,
            sim::RouteCostMode::Balanced
        );

        if (!result.success || result.routes.empty()) {
            show_status(result.error);
            clear_route_preview();
            return true;
        }

        pending_routes = result.routes;
        pending_target_beacon = beacon->id;
        selected_pending_route = 0;
        show_status("Построено маршрутов: " + std::to_string(pending_routes.size())
            + ". Enter — запуск, Esc — отмена");

        return true;
    }

    // Рисует направленный эффект текущего варп-прыжка
    void draw_warp_effects() {
        for (const sim::Spacecraft& ship : simulation_state.spacecrafts()) {
            if (ship.current_system_id != simulation_state.active_star_system_id_value()) {
                continue;
            }

            if (!ship.warp_drive.active()) {
                continue;
            }

            const sim::WarpDrive& warp = ship.warp_drive;
            const double duration = warp.state == sim::WarpState::Preparing
                ? warp.preparation_duration
                : warp.state == sim::WarpState::Opening
                    ? warp.opening_duration
                    : warp.state == sim::WarpState::Transit
                        ? warp.transit_duration
                        : warp.state == sim::WarpState::Exiting
                            ? warp.exit_duration
                            : warp.cooldown_duration;
            const double progress = sim::clamp(warp.state_timer / std::max(duration, 1e-6), 0.0, 1.0);
            const sf::Vector2f center = world_to_screen(ship.body.position);
            const sim::Vec2 forward = sim::rotated({1.0, 0.0}, ship.body.angle);
            const sim::Vec2 side = sim::perpendicular(forward);
            const sim::Vec2 nose = ship.body.position + forward * (ship.length * 0.58);
            const sim::Vec2 stern = ship.body.position - forward * (ship.length * 0.48);
            const double pulse = 0.5 + 0.5 * std::sin(visual_time * 18.0);
            const double length_factor = warp.state == sim::WarpState::Preparing ? 0.45 + 0.35 * progress
                : warp.state == sim::WarpState::Opening ? 0.8 + 1.2 * progress
                : warp.state == sim::WarpState::Transit ? 2.4
                : warp.state == sim::WarpState::Exiting ? 1.7 * (1.0 - progress)
                : 0.7 * (1.0 - progress);
            const double effect_length = ship.length * length_factor;
            const double effect_width = ship.width * (0.35 + 0.25 * pulse);

            auto draw_energy_line = [&](const sim::Vec2& start,
                                        const sim::Vec2& end,
                                        sf::Color color) {
                const sf::Vertex line[]{
                    sf::Vertex(world_to_screen(start), color),
                    sf::Vertex(world_to_screen(end), sf::Color(color.r, color.g, color.b, 25))
                };

                window.draw(line, 2, sf::Lines, sf::BlendAdd);
            };

            if (warp.state == sim::WarpState::Preparing) {
                for (int index = -2; index <= 2; index++) {
                    const double offset = static_cast<double>(index) * ship.width * 0.16;
                    const sim::Vec2 start = stern + side * offset;
                    const sim::Vec2 end = ship.body.position + side * offset
                        + forward * (ship.length * (0.15 + 0.25 * progress));

                    draw_energy_line(start, end, sf::Color(70, 225, 255, 95));
                }
            }

            if (warp.state == sim::WarpState::Opening
                || warp.state == sim::WarpState::Transit) {
                sf::ConvexShape lens(4);

                lens.setPoint(0, world_to_screen(nose + forward * effect_length));
                lens.setPoint(1, world_to_screen(nose + side * effect_width));
                lens.setPoint(2, world_to_screen(nose - forward * (ship.length * 0.12)));
                lens.setPoint(3, world_to_screen(nose - side * effect_width));
                lens.setFillColor(sf::Color(50, 210, 255, warp.state == sim::WarpState::Transit ? 75 : 45));
                lens.setOutlineThickness(1.0f);
                lens.setOutlineColor(sf::Color(130, 245, 255, 150));
                window.draw(lens, sf::BlendAdd);
            }

            if (warp.state == sim::WarpState::Transit
                || warp.state == sim::WarpState::Exiting
                || warp.state == sim::WarpState::Cooldown) {
                for (int index = -3; index <= 3; index++) {
                    const double offset = static_cast<double>(index) * ship.width * 0.12;
                    const sim::Vec2 start = stern + side * offset - forward * (effect_length * 0.65);
                    const sim::Vec2 end = nose + side * offset + forward * (effect_length * 0.45);

                    draw_energy_line(start, end, sf::Color(95, 235, 255, 145));
                }
            }

            if (warp.current_route_index + 1 < warp.route.beacon_ids.size()) {
                const sim::NavigationBeacon* target = simulation_state.find_beacon(
                    warp.route.beacon_ids[warp.current_route_index + 1]
                );

                if (target) {
                    const sf::Vertex line[]{
                        sf::Vertex(center, sf::Color(60, 210, 255, 80)),
                        sf::Vertex(world_to_screen(target->body.position), sf::Color(60, 210, 255, 25))
                    };
                    window.draw(line, 2, sf::Lines, sf::BlendAdd);
                }
            }
        }
    }

    // Рисует спрайт или запасной корпус
    void draw_texture_sprite(const sf::Texture& texture, bool loaded, const sim::Vec2& position,
                           double angle, double length, double width, sf::Color fallback,
                           bool preserve_aspect = false,
                           sf::Color tint = sf::Color::White) {
        const sf::Vector2f center = world_to_screen(position);
        if (loaded && length * zoom >= 8.0) {
            sf::Sprite sprite(texture);
            const sf::Vector2u size = texture.getSize();
            sprite.setOrigin(size.x * 0.5f, size.y * 0.5f);
            sprite.setPosition(center);
            const float scale_x = static_cast<float>(length * zoom / size.x);
            const float scale_y = static_cast<float>(width * zoom / size.y);
            if (preserve_aspect) {
                const float uniform_scale = std::min(scale_x, scale_y);
                sprite.setScale(uniform_scale, uniform_scale);
            } else {
                sprite.setScale(scale_x, scale_y);
            }
            sprite.setRotation(static_cast<float>(-angle * 180.0 / sim::constants::pi));
            sprite.setColor(tint);
            window.draw(sprite);
        } else {
            sf::ConvexShape shape(6);
            const std::array<sim::Vec2, 6> points{{
                {length * 0.5, 0.0}, {length * 0.1, width * 0.5},
                {-length * 0.5, width * 0.38}, {-length * 0.45, 0.0},
                {-length * 0.5, -width * 0.38}, {length * 0.1, -width * 0.5}
            }};
            for (std::size_t i = 0; i < points.size(); ++i) {
                shape.setPoint(i, world_to_screen(position + sim::rotated(points[i], angle)));
            }
            shape.setFillColor(fallback);
            shape.setOutlineThickness(1.0f);
            shape.setOutlineColor(sf::Color(190, 215, 225));
            window.draw(shape);
        }
    }

    // Рисует станцию, щит и порты
    void draw_station() {
        const auto& station = simulation_state.station();
        const sim::Vec2 structural_origin = station.structural_origin();
        const sf::Vector2f center = world_to_screen(structural_origin);
        // Щит виден только при разумном экранном размере
        const float shield = static_cast<float>(station.shield_radius * zoom);
        if (shield > 4.0f && shield < 20'000.0f) {
            sf::CircleShape field(shield, 180);
            field.setOrigin(shield, shield);
            field.setPosition(center);
            field.setFillColor(sf::Color(25, 110, 205, 9));
            field.setOutlineThickness(1.2f);
            field.setOutlineColor(sf::Color(70, 185, 255, 90));
            window.draw(field, sf::BlendAdd);
            for (int i = 0; i < 5; ++i) {
                const float angle = static_cast<float>(visual_time * 0.32 + i * 1.256);
                const sf::Vector2f point(center.x + std::cos(angle) * shield,
                                         center.y + std::sin(angle) * shield);
                sf::CircleShape spark(2.0f);
                spark.setOrigin(spark.getRadius(), spark.getRadius());
                spark.setPosition(point);
                spark.setFillColor(sf::Color(80, 210, 255, 145));
                window.draw(spark, sf::BlendAdd);
            }
        }
        // Корпус станции рисуется поверх поля
        draw_texture_sprite(station_texture, station_loaded, structural_origin,
                          station.body.angle, station.width, station.height,
                          sf::Color(75, 86, 99), true);

        // Порты показывают занятость и готовность к стыковке
        const sim::DockingSolution solution = simulation_state.docking_solution();
        for (const auto& port : station.ports) {
            const sf::Vector2f point = world_to_screen(station.world_point(port.local_position));
            const sim::Vec2 world_normal = station.world_direction(port.outward_normal);
            const sf::Vector2f end = world_to_screen(station.world_point(port.local_position)
                + world_normal * 35.0);
            sf::Color color = port.occupied_ship ? sf::Color(255, 165, 60) : sf::Color(90, 220, 180);
            if (solution.has_port && solution.port_id == port.id) {
                color = solution.can_dock ? sf::Color(80, 255, 120) : sf::Color(255, 225, 75);
            }
            sf::CircleShape marker(std::max(2.0f, static_cast<float>(8.0 * zoom)), 20);
            marker.setOrigin(marker.getRadius(), marker.getRadius());
            marker.setPosition(point);
            marker.setFillColor(sf::Color::Transparent);
            marker.setOutlineThickness(1.2f);
            marker.setOutlineColor(color);
            window.draw(marker);
            const sf::Vertex line[]{sf::Vertex(point, color), sf::Vertex(end, color)};
            window.draw(line, 2, sf::Lines);
        }
    }

    // Рисует крест в мировой точке
    void draw_debug_cross(
        const sim::Vec2& position,
        sf::Color color,
        float half_size = 5.0f
    ) {
        const sf::Vector2f center = world_to_screen(position);
        const sf::Vertex horizontal[]{
            sf::Vertex({center.x - half_size, center.y}, color),
            sf::Vertex({center.x + half_size, center.y}, color)
        };
        const sf::Vertex vertical[]{
            sf::Vertex({center.x, center.y - half_size}, color),
            sf::Vertex({center.x, center.y + half_size}, color)
        };

        window.draw(horizontal, 2, sf::Lines);
        window.draw(vertical, 2, sf::Lines);
    }

    // Рисует окружность коллайдера F1
    void draw_debug_circle(
        const sim::Vec2& position,
        double world_radius,
        sf::Color color
    ) {
        const sf::Vector2f center = world_to_screen(position);
        const float radius = static_cast<float>(world_radius * zoom);
        const sf::Vector2u size = window.getSize();

        if (center.x + radius < 0.0f || center.y + radius < 0.0f
            || center.x - radius > size.x || center.y - radius > size.y) {
            return;
        }

        if (radius < 1.5f) {
            draw_debug_cross(position, color, 3.0f);
            return;
        }

        if (radius > 20'000.0f) {
            return;
        }

        sf::CircleShape outline(radius, 72);
        outline.setOrigin(radius, radius);
        outline.setPosition(center);
        outline.setFillColor(sf::Color::Transparent);
        outline.setOutlineThickness(1.0f);
        outline.setOutlineColor(color);
        window.draw(outline);
    }

    // Рисует порты и доковые коридоры F1
    void draw_debug_docking_corridors() {
        const sim::OrbitalStation& station = simulation_state.station();

        for (const sim::DockingPort& port : station.ports) {
            const sim::Vec2 inner = station.world_point(port.local_position)
                - station.world_direction(port.outward_normal) * 5.0;
            const sim::Vec2 normal = station.world_direction(port.outward_normal);
            const sim::Vec2 tangent = sim::perpendicular(normal);
            const sim::Vec2 outer = station.world_point(port.local_position)
                + normal * port.corridor_length;
            sf::ConvexShape corridor(4);

            corridor.setPoint(0, world_to_screen(inner + tangent * port.corridor_half_width));
            corridor.setPoint(1, world_to_screen(outer + tangent * port.corridor_half_width));
            corridor.setPoint(2, world_to_screen(outer - tangent * port.corridor_half_width));
            corridor.setPoint(3, world_to_screen(inner - tangent * port.corridor_half_width));
            corridor.setFillColor(sf::Color(45, 220, 130, 18));
            corridor.setOutlineThickness(1.0f);
            corridor.setOutlineColor(sf::Color(65, 235, 145, 150));
            window.draw(corridor);

            const sim::Vec2 port_position = station.world_point(port.local_position);
            const sim::Vec2 normal_end = port_position + normal * 35.0;
            const sf::Vertex normal_line[]{
                sf::Vertex(world_to_screen(port_position), sf::Color(100, 255, 170)),
                sf::Vertex(world_to_screen(normal_end), sf::Color(100, 255, 170))
            };

            window.draw(normal_line, 2, sf::Lines);
            draw_debug_cross(port_position, sf::Color(100, 255, 170), 4.0f);

            const sf::Vector2f label = world_to_screen(outer + normal * 12.0);
            draw_text(
                port.name + " #" + std::to_string(port.id),
                label.x,
                label.y,
                11.0f * ui_scale(),
                port.occupied_ship
                    ? sf::Color(255, 175, 75)
                    : sf::Color(105, 245, 165)
            );
        }
    }

    // Рисует диагностику станции
    void draw_debug_station_geometry() {
        const sim::OrbitalStation& station = simulation_state.station();

        for (const sim::StationCollider& collider : station.colliders) {
            draw_debug_circle(
                station.world_point(collider.local_center),
                collider.radius,
                sf::Color(255, 155, 55, 210)
            );
        }

        draw_debug_circle(
            station.structural_origin(),
            station.shield_radius,
            sf::Color(70, 175, 255, 175)
        );
        draw_debug_cross(
            station.body.position,
            sf::Color(255, 80, 80),
            7.0f
        );
        draw_debug_cross(
            station.structural_origin(),
            sf::Color(245, 245, 245),
            6.0f
        );
        draw_debug_docking_corridors();
    }

    // Рисует коллайдеры объектов
    void draw_debug_entity_colliders() {
        const std::uint32_t system_id = simulation_state.active_star_system_id_value();

        for (const sim::Spacecraft& ship : simulation_state.spacecrafts()) {
            if (ship.current_system_id != system_id) {
                continue;
            }

            for (const sim::CircleCollider& collider : ship.colliders) {
                draw_debug_circle(
                    ship.body.position + sim::rotated(
                        collider.local_center,
                        ship.body.angle
                    ),
                    collider.radius,
                    sf::Color(65, 220, 255, 220)
                );
            }

            draw_debug_cross(ship.body.position, sf::Color(80, 235, 255), 5.0f);
        }

        for (const sim::Asteroid& asteroid : simulation_state.asteroids()) {
            if (asteroid.current_system_id != system_id) {
                continue;
            }

            const sf::Color color = asteroid.motion == sim::AsteroidMotion::Static
                ? sf::Color(185, 195, 195, 210)
                : asteroid.motion == sim::AsteroidMotion::Inertial
                    ? sf::Color(255, 190, 85, 210)
                    : sf::Color(90, 185, 255, 210);

            draw_debug_circle(asteroid.body.position, asteroid.radius, color);
        }

        for (const sim::Missile& missile : simulation_state.missiles()) {
            if (missile.current_system_id != system_id) {
                continue;
            }

            draw_debug_circle(
                missile.body.position,
                missile.collision_radius,
                sf::Color(255, 70, 210, 230)
            );
        }

        for (const sim::Projectile& projectile : simulation_state.projectiles()) {
            if (projectile.current_system_id != system_id) {
                continue;
            }

            draw_debug_circle(
                projectile.body.position,
                projectile.radius,
                sf::Color(245, 245, 245, 230)
            );
        }
    }

    // Рисует стрелку физического вектора
    void draw_debug_arrow(
        const sim::Vec2& origin,
        const sim::Vec2& vector,
        float maximum_length,
        sf::Color color,
        const std::string& label
    ) {
        const double magnitude = vector.length();

        if (magnitude <= 1e-9) {
            return;
        }

        const sf::Vector2f start = world_to_screen(origin);
        const sim::Vec2 direction = vector / magnitude;
        const float length = std::min(
            maximum_length,
            24.0f + 21.0f * static_cast<float>(std::log10(1.0 + magnitude))
        );
        const sf::Vector2f screen_direction{
            static_cast<float>(direction.x),
            static_cast<float>(-direction.y)
        };
        const sf::Vector2f end{
            start.x + screen_direction.x * length,
            start.y + screen_direction.y * length
        };
        const sf::Vector2f side{-screen_direction.y, screen_direction.x};
        const sf::Vertex shaft[]{sf::Vertex(start, color), sf::Vertex(end, color)};
        sf::ConvexShape head(3);

        window.draw(shaft, 2, sf::Lines);
        head.setPoint(0, end);
        head.setPoint(1, {
            end.x - screen_direction.x * 10.0f + side.x * 5.0f,
            end.y - screen_direction.y * 10.0f + side.y * 5.0f
        });
        head.setPoint(2, {
            end.x - screen_direction.x * 10.0f - side.x * 5.0f,
            end.y - screen_direction.y * 10.0f - side.y * 5.0f
        });
        head.setFillColor(color);
        window.draw(head);
        draw_text(
            label,
            end.x + 5.0f,
            end.y - 18.0f,
            12.0f * ui_scale(),
            color
        );
    }

    // Рисует скорость и отклонение от круговой
    void draw_debug_velocity_vectors() {
        std::optional<sim::Vec2> position;
        std::optional<sim::Vec2> velocity;

        if (camera.mode == CameraMode::FollowShip) {
            position = simulation_state.active_spacecraft().body.position;
            velocity = simulation_state.active_spacecraft().body.velocity;
        } else if (camera.mode == CameraMode::FollowMissile
            && camera.followed_missile) {
            const sim::Missile* missile = simulation_state.find_missile(
                *camera.followed_missile
            );

            if (missile && missile->current_system_id
                == simulation_state.active_star_system_id_value()) {
                position = missile->body.position;
                velocity = missile->body.velocity;
            }
        } else if (camera.mode == CameraMode::FollowStation) {
            if (simulation_state.station().current_system_id
                == simulation_state.active_star_system_id_value()) {
                position = simulation_state.station().structural_origin();
                velocity = simulation_state.station().body.velocity;
            }
        }

        if (!position || !velocity) {
            return;
        }

        draw_debug_arrow(
            *position,
            *velocity,
            120.0f,
            sf::Color(80, 255, 125),
            "v abs " + engineering(velocity->length(), "m/s")
        );

        const sim::Vec2 relative_velocity = *velocity
            - simulation_state.circular_orbit_velocity_at(*position);

        draw_debug_arrow(
            *position,
            relative_velocity,
            90.0f,
            sf::Color(255, 220, 70),
            "Δv круг " + engineering(relative_velocity.length(), "m/s")
        );
    }

    // Рисует диагностический слой F1
    void draw_debug_world_overlay() {
        if (active_system_is_solar()) {
            for (const sim::GravitySource& source
                 : simulation_state.gravity_sources_value()) {
                draw_debug_circle(
                    source.position,
                    source.radius,
                    sf::Color(255, 75, 75, 210)
                );
            }
        }

        if (simulation_state.station().current_system_id
            == simulation_state.active_star_system_id_value()) {
            draw_debug_station_geometry();
        }
        draw_debug_entity_colliders();
        draw_debug_velocity_vectors();
    }

    // Строит неровный контур астероида
    std::vector<sf::Vector2f> asteroid_points(const sim::Asteroid& asteroid) const {
        std::vector<sf::Vector2f> result;
        std::uint32_t state = asteroid.geometry_seed;
        for (int i = 0; i < 11; ++i) {
            state = state * 1664525u + 1013904223u;
            const double radius = asteroid.radius * (0.76 + 0.24 * ((state >> 8) & 0xffff) / 65535.0);
            const double angle = 2.0 * sim::constants::pi * i / 11.0;
            result.push_back(world_to_screen(asteroid.body.position + sim::rotated(
                {std::cos(angle) * radius, std::sin(angle) * radius}, asteroid.body.angle)));
        }
        return result;
    }

    // Рисует астероиды и выбранную цель
    void draw_asteroids() {
        for (const auto& asteroid : simulation_state.asteroids()) {
            if (asteroid.current_system_id != simulation_state.active_star_system_id_value()) {
                continue;
            }

            const sf::Vector2f center = world_to_screen(asteroid.body.position);
            const float radius = static_cast<float>(asteroid.radius * zoom);
            const sf::Vector2u size = window.getSize();
            if (center.x < -radius || center.y < -radius
                || center.x > size.x + radius || center.y > size.y + radius) continue;
            sf::Color color = asteroid.motion == sim::AsteroidMotion::Static
                ? sf::Color(126, 128, 136) : asteroid.motion == sim::AsteroidMotion::Inertial
                ? sf::Color(158, 119, 84) : sf::Color(95, 145, 170);
            if (asteroid.shield_affected) color = sf::Color(90, 220, 255);
            if (radius < 3.0f) {
                sf::CircleShape dot(3.0f);
                dot.setOrigin(3.0f, 3.0f);
                dot.setPosition(center);
                dot.setFillColor(color);
                window.draw(dot);
            } else {
                const auto points = asteroid_points(asteroid);
                sf::ConvexShape shape(points.size());
                for (std::size_t i = 0; i < points.size(); ++i) shape.setPoint(i, points[i]);
                shape.setFillColor(color);
                shape.setOutlineThickness(1.0f);
                shape.setOutlineColor(sf::Color(205, 210, 220));
                window.draw(shape);
            }
            if (simulation_state.selected_target() == asteroid.id) {
                sf::CircleShape lock(std::max(9.0f, radius + 6.0f), 24);
                lock.setOrigin(lock.getRadius(), lock.getRadius());
                lock.setPosition(center);
                lock.setFillColor(sf::Color::Transparent);
                lock.setOutlineThickness(1.4f);
                lock.setOutlineColor(simulation_state.selected_target_in_range()
                    ? sf::Color(70, 230, 255) : sf::Color(255, 150, 60));
                window.draw(lock);
            }
        }
    }

    // Рисует ракеты и их выхлоп
    void draw_missiles() {
        for (const auto& missile : simulation_state.missiles()) {
            if (missile.current_system_id != simulation_state.active_star_system_id_value()) {
                continue;
            }

            const bool homing = missile.type == sim::MissileType::Homing;

            const sf::Texture& texture = missile.heavy_sprite
                ? (homing ? heavy_homing_missile_texture : heavy_standard_missile_texture)
                : (homing ? homing_missile_texture : standard_missile_texture);
            const bool loaded = missile.heavy_sprite
                ? (homing ? heavy_homing_missile_loaded : heavy_standard_missile_loaded)
                : (homing ? homing_missile_loaded : standard_missile_loaded);
            const double length = missile.heavy_sprite
                ? (homing ? 34.0 : 28.0)
                : (homing ? 10.0 : 8.0);
            const double width = missile.heavy_sprite
                ? (homing ? 9.0 : 7.0)
                : (homing ? 3.0 : 2.5);

            if (missile.actual_thrust > 0.0) {
                const sim::Vec2 nozzle = missile.body.position
                    - sim::rotated({length * 0.5, 0.0}, missile.body.angle);
                const double exhaust_length = missile.heavy_sprite ? 38.0 : 10.0;
                const sim::Vec2 tail = nozzle
                    - sim::rotated({exhaust_length, 0.0}, missile.body.angle)
                    * (0.8 + 0.2 * std::sin(visual_time * 30.0 + missile.id));

                sf::Vertex flame[]{
                    sf::Vertex(world_to_screen(nozzle), sf::Color::White),
                    sf::Vertex(world_to_screen(tail), sf::Color(40, 160, 255, 40))
                };
                window.draw(flame, 2, sf::Lines, sf::BlendAdd);
            }

            draw_texture_sprite(texture, loaded, missile.body.position, missile.body.angle,
                              length, width, homing ? sf::Color(75, 195, 220)
                                                   : sf::Color(225, 170, 55),
                              true);
        }
    }

    // Рисует трассеры рельсотрона
    void draw_projectiles() {
        for (const auto& projectile : simulation_state.projectiles()) {
            if (projectile.current_system_id != simulation_state.active_star_system_id_value()) {
                continue;
            }

            const sim::Vec2 tail = projectile.body.position
                - projectile.body.velocity.normalized() * 18.0;
            const sf::Vertex tracer[]{
                sf::Vertex(world_to_screen(tail), sf::Color(70, 190, 255, 40)),
                sf::Vertex(world_to_screen(projectile.body.position), sf::Color(235, 250, 255))
            };
            window.draw(tracer, 2, sf::Lines, sf::BlendAdd);
        }
    }

    // Рисует частицы ударов и разрушений
    void draw_effect_particles() {
        for (const auto& particle : particles) {
            if (particle.current_system_id
                != simulation_state.active_star_system_id_value()) {
                continue;
            }

            const double remaining = sim::clamp(1.0 - particle.age / particle.lifetime, 0.0, 1.0);
            const float radius = std::max(0.8f,
                static_cast<float>(particle.size * zoom * (0.4 + 0.6 * remaining)));
            sf::CircleShape shape(radius, 14);
            shape.setOrigin(radius, radius);
            shape.setPosition(world_to_screen(particle.position));
            sf::Color color = particle.color;
            color.a = static_cast<sf::Uint8>(color.a * remaining);
            shape.setFillColor(color);
            window.draw(shape, sf::BlendAdd);
        }
    }

    // Рисует сопла и пламя двигателей
    void draw_engine_effects(const sim::Spacecraft& ship) {
        // Размер эффекта зависит от класса корабля
        const bool medium = ship.spacecraft_class == sim::SpacecraftClass::MediumCruiser;
        const bool battleship = ship.spacecraft_class == sim::SpacecraftClass::HeavyBattleship;
        const bool detailed_sprite = battleship
            ? battleship_loaded
            : medium ? cruiser_loaded : interceptor_loaded;

        // Каждое пламя начинается в физической точке двигателя
        for (const auto& engine : ship.engines) {
            const sim::Vec2 nozzle_world = ship.body.position
                + sim::rotated(engine.local_position, ship.body.angle);
            const bool main_engine = engine.role == sim::EngineRole::Main;
            const double aperture_radius = battleship
                ? (main_engine ? 20.0 : 12.0)
                : medium ? (main_engine ? 5.8 : 3.8)
                : (main_engine ? 1.7 : 1.05);
            if (diagnostics_visible || !detailed_sprite) {
                const float nozzle_radius = std::max(1.2f,
                    static_cast<float>(aperture_radius * zoom));
                sf::CircleShape nozzle(nozzle_radius, 24);
                nozzle.setOrigin(nozzle_radius, nozzle_radius);
                nozzle.setPosition(world_to_screen(nozzle_world));
                nozzle.setFillColor(sf::Color(25, 31, 38, 185));
                nozzle.setOutlineThickness(1.0f);
                nozzle.setOutlineColor(diagnostics_visible ? sf::Color(80, 225, 255, 190)
                                                    : sf::Color(115, 135, 145));
                window.draw(nozzle);
            }
            if (engine.actual_thrust <= 0.0) continue;

            // Реверсивный факел короче и направлен вперед
            const double full_reverse_thrust = engine.maximum_thrust * engine.reverse_thrust_factor;
            const double throttle = engine.reversing
                ? engine.actual_thrust / std::max(full_reverse_thrust, 1.0)
                : engine.actual_thrust / engine.maximum_thrust;
            const double pulse = 0.90 + 0.10 * std::sin(
                visual_time * 34.0 + engine.local_position.y * 0.37);
            const double flame_length = (engine.reversing
                ? (battleship ? (main_engine ? 70.0 : 45.0)
                    : medium ? 30.0 : 9.0)
                : (battleship ? (main_engine ? 210.0 : 125.0)
                    : medium ? (main_engine ? 82.0 : 58.0)
                    : (main_engine ? 25.0 : 18.0)))
                * throttle * pulse;
            const double flame_width = aperture_radius
                * (engine.reversing ? 0.75 : 1.65) * (0.75 + 0.25 * throttle);
            const double exhaust_angle = engine.reversing
                ? ship.body.angle
                : ship.body.angle + engine.gimbal_angle + sim::constants::pi;
            const sim::Vec2 exhaust_direction = sim::rotated({1.0, 0.0}, exhaust_angle);
            const sim::Vec2 side = sim::perpendicular(exhaust_direction);

            // Несколько конусов создают объемное ядро пламени
            auto draw_cone = [&](double length_scale, double width_scale, sf::Color color) {
                sf::ConvexShape cone(3);
                cone.setPoint(0, world_to_screen(nozzle_world + side * (flame_width * width_scale)));
                cone.setPoint(1, world_to_screen(nozzle_world
                    + exhaust_direction * (flame_length * length_scale)));
                cone.setPoint(2, world_to_screen(nozzle_world - side * (flame_width * width_scale)));
                cone.setFillColor(color);
                window.draw(cone, sf::BlendAdd);
            };
            draw_cone(1.15, 1.35, engine.reversing
                ? sf::Color(255, 125, 55, 75) : sf::Color(35, 120, 255, 105));
            draw_cone(0.88, 0.82, engine.reversing
                ? sf::Color(255, 190, 95, 155) : sf::Color(80, 200, 255, 175));
            draw_cone(0.58, 0.34, sf::Color(225, 250, 255, 235));

            const float glow_radius = std::max(1.0f,
                static_cast<float>(flame_width * zoom * 0.8));
            sf::CircleShape glow(glow_radius, 20);
            glow.setOrigin(glow_radius, glow_radius);
            glow.setPosition(world_to_screen(nozzle_world));
            glow.setFillColor(engine.reversing ? sf::Color(255, 155, 80, 150)
                                               : sf::Color(135, 225, 255, 180));
            window.draw(glow, sf::BlendAdd);

            // Частицы продолжают факел за основным конусом
            for (int i = 0; i < 4; ++i) {
                const double phase = std::fmod(visual_time * (2.2 + i * 0.17)
                    + engine.local_position.y * 0.013 + i * 0.23, 1.0);
                const sim::Vec2 particle_position = nozzle_world
                    + exhaust_direction * (flame_length * (0.45 + phase * 0.8))
                    + side * (std::sin(phase * 19.0 + i) * flame_width * 0.65);
                const float radius = std::max(0.65f,
                    static_cast<float>((1.0 - phase) * flame_width * zoom * 0.32));
                sf::CircleShape particle(radius, 12);
                particle.setOrigin(radius, radius);
                particle.setPosition(world_to_screen(particle_position));
                particle.setFillColor(engine.reversing ? sf::Color(255, 150, 70, 100)
                                                       : sf::Color(85, 190, 255, 110));
                window.draw(particle, sf::BlendAdd);
            }
        }
    }

    // Рисует корабли и башни
    void draw_spacecrafts() {
        for (const auto& ship : simulation_state.spacecrafts()) {
            if (ship.current_system_id != simulation_state.active_star_system_id_value()) {
                continue;
            }

            const bool medium = ship.spacecraft_class == sim::SpacecraftClass::MediumCruiser;
            const bool battleship = ship.spacecraft_class
                == sim::SpacecraftClass::HeavyBattleship;
            const sf::Texture& texture = battleship
                ? battleship_texture
                : medium ? cruiser_texture : interceptor_texture;
            const bool texture_loaded = battleship
                ? battleship_loaded
                : medium ? cruiser_loaded : interceptor_loaded;

            draw_texture_sprite(texture, texture_loaded,
                              ship.body.position, ship.body.angle, ship.length, ship.width,
                              battleship ? sf::Color(48, 57, 68)
                              : medium ? sf::Color(62, 70, 80)
                              : sf::Color(105, 125, 138),
                              medium || battleship, ship.alive() ? sf::Color::White
                                                    : sf::Color(72, 66, 62, 175));

            // Реверсивный факел рисуется поверх корпуса
            draw_engine_effects(ship);

            if (ship.length * zoom < 5.0) {
                const sf::Vector2f center = world_to_screen(ship.body.position);
                sf::CircleShape marker(4.0f, 24);
                marker.setOrigin(4.0f, 4.0f);
                marker.setPosition(center);
                marker.setFillColor(ship.id == simulation_state.active_spacecraft_id_value()
                    ? sf::Color(85, 230, 255)
                    : sf::Color(170, 205, 220));
                window.draw(marker);
            }
            for (const auto& turret : ship.turrets) {
                const sim::Vec2 base = ship.body.position
                    + sim::rotated(turret.local_position, ship.body.angle);
                const double angle = ship.body.angle + turret.local_angle;
                const sim::Vec2 muzzle = base + sim::rotated({24.0, 0.0}, angle);
                sf::Vertex barrel[]{sf::Vertex(world_to_screen(base), sf::Color(85, 95, 108)),
                                   sf::Vertex(world_to_screen(muzzle), sf::Color(190, 210, 220))};
                window.draw(barrel, 2, sf::Lines);
                if (turret.muzzle_flash_timer > 0.0) {
                    sf::CircleShape flash(5.0f);
                    flash.setOrigin(5.0f, 5.0f);
                    flash.setPosition(world_to_screen(muzzle));
                    flash.setFillColor(sf::Color(180, 235, 255, 210));
                    window.draw(flash, sf::BlendAdd);
                }
            }
            if (!ship.alive()) {
                for (int i = 0; i < 7; ++i) {
                    const double angle = ship.body.angle + (0.35 + i * 0.73);
                    const sim::Vec2 start = ship.body.position
                        + sim::rotated({ship.length * (0.02 + 0.025 * (i % 3)), 0.0}, angle);
                    const sim::Vec2 end = start + sim::rotated(
                        {ship.length * (0.08 + 0.015 * (i % 2)), 0.0}, angle + 0.4);
                    const sf::Vertex crack[]{
                        sf::Vertex(world_to_screen(start), sf::Color(18, 12, 10, 230)),
                        sf::Vertex(world_to_screen(end), sf::Color(5, 4, 4, 210))
                    };
                    window.draw(crack, 2, sf::Lines);
                }
            }
            if (ship.id == simulation_state.active_spacecraft_id_value() && ship.alive()) {
                const double half_length = ship.length * 0.5 + 4.0;
                const double half_width = ship.width * 0.5 + 4.0;
                const double arm = std::min(ship.length, ship.width) * 0.16 + 2.0;
                const sf::Color color(85, 230, 255, 175);
                const std::array<sim::Vec2, 4> corners{{
                    {half_length, half_width}, {half_length, -half_width},
                    {-half_length, half_width}, {-half_length, -half_width}
                }};
                for (const auto& corner : corners) {
                    const double sign_x = corner.x > 0.0 ? -1.0 : 1.0;
                    const double sign_y = corner.y > 0.0 ? -1.0 : 1.0;
                    const sim::Vec2 world_corner = ship.body.position
                        + sim::rotated(corner, ship.body.angle);
                    const sim::Vec2 horizontal = ship.body.position
                        + sim::rotated(corner + sim::Vec2{sign_x * arm, 0.0}, ship.body.angle);
                    const sim::Vec2 vertical = ship.body.position
                        + sim::rotated(corner + sim::Vec2{0.0, sign_y * arm}, ship.body.angle);
                    const sf::Vertex h[]{sf::Vertex(world_to_screen(world_corner), color),
                                         sf::Vertex(world_to_screen(horizontal), color)};
                    const sf::Vertex v[]{sf::Vertex(world_to_screen(world_corner), color),
                                         sf::Vertex(world_to_screen(vertical), color)};
                    window.draw(h, 2, sf::Lines);
                    window.draw(v, 2, sf::Lines);
                }
            }
        }
    }

    // Рисует дальность захвата HOMING
    void draw_lock_range() {
        if (simulation_state.selected_weapon() != sim::WeaponType::HomingMissile) return;

        const float radius = static_cast<float>(simulation_state.active_spacecraft().target_acquisition_range * zoom);

        if (radius < 6.0f || radius > 10'000.0f) return;

        sf::CircleShape circle(radius, 160);
        circle.setOrigin(radius, radius);
        circle.setPosition(world_to_screen(simulation_state.active_spacecraft().body.position));
        circle.setFillColor(sf::Color::Transparent);
        circle.setOutlineThickness(1.0f);
        circle.setOutlineColor(sf::Color(70, 205, 235, 85));
        window.draw(circle);
    }

    // Возвращает границы панели РЛС
    sf::FloatRect radar_bounds() const {
        const float scale = ui_scale();
        const float size = 300.0f * scale;

        return {static_cast<float>(window.getSize().x) - size - 12.0f * scale, 12.0f * scale, size, size};
    }

    // Проецирует мировую точку на РЛС
    std::optional<sf::Vector2f> radar_position(const sim::Vec2& world) const {
        const double range = simulation_state.active_spacecraft().radar_range;
        const sim::Vec2 relative = world - simulation_state.active_spacecraft().body.position;

        if (relative.length_squared() > range * range) return std::nullopt;

        const sf::FloatRect bounds = radar_bounds();
        const sf::Vector2f center(bounds.left + bounds.width * 0.5f, bounds.top + bounds.height * 0.5f);
        const double scale = bounds.width * 0.46 / range;

        return sf::Vector2f(
            static_cast<float>(center.x + relative.x * scale),
            static_cast<float>(center.y - relative.y * scale)
        );
    }

    // Выбирает контакт на РЛС
    bool handle_radar_click(sf::Vector2i mouse) {
        const sf::FloatRect bounds = radar_bounds();
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        if (!bounds.contains(point)) return false;
        // Ищем ближайшую к курсору отметку астероида
        const sim::Asteroid* nearest = nullptr;
        float nearest_distance = 12.0f * ui_scale();
        for (const auto& asteroid : simulation_state.asteroids()) {
            if (asteroid.current_system_id != simulation_state.active_star_system_id_value()) {
                continue;
            }

            const auto contact = radar_position(asteroid.body.position);
            if (!contact) continue;
            const float dx = contact->x - point.x;
            const float dy = contact->y - point.y;
            const float distance = std::sqrt(dx * dx + dy * dy);
            if (distance < nearest_distance) {
                nearest = &asteroid;
                nearest_distance = distance;
            }
        }
        if (nearest) {
            const auto result = simulation_state.select_target(nearest->id);
            show_status(result.status == sim::TargetSelectionStatus::Acquired ? "Цель захвачена с РЛС" : "Контакт вне дальности пуска");
        }
        return true;
    }

    // Рисует отметку на РЛС
    void draw_radar_blip(const sim::Vec2& world, float radius, sf::Color color) {
        const auto position = radar_position(world);
        if (!position) return;

        sf::CircleShape blip(radius * ui_scale(), 16);
        blip.setOrigin(blip.getRadius(), blip.getRadius());
        blip.setPosition(*position);
        blip.setFillColor(color);
        window.draw(blip, sf::BlendAdd);
    }

    // Рисует РЛС и ее контакты
    void draw_radar() {
        const sf::FloatRect bounds = radar_bounds();
        const sf::Vector2f center(bounds.left + bounds.width * 0.5f, bounds.top + bounds.height * 0.5f);
        const float radius = bounds.width * 0.47f;
        // Рисуем экран и кольца дальности
        sf::CircleShape screen(radius, 96);
        screen.setOrigin(radius, radius);
        screen.setPosition(center);
        screen.setFillColor(sf::Color(5, 26, 22, 225));
        screen.setOutlineThickness(2.0f);
        screen.setOutlineColor(sf::Color(70, 190, 130));
        window.draw(screen);
        for (int i = 1; i <= 4; ++i) {
            sf::CircleShape ring(radius * i / 4.0f, 72);
            ring.setOrigin(ring.getRadius(), ring.getRadius());
            ring.setPosition(center);
            ring.setFillColor(sf::Color::Transparent);
            ring.setOutlineThickness(1.0f);
            ring.setOutlineColor(sf::Color(55, 150, 105, 65));
            window.draw(ring);
        }
        // Шлейф лучей имитирует вращающийся сканер
        const double scan = visual_time * 1.8;
        for (int i = 14; i >= 0; --i) {
            const double angle = scan - i * 0.04;
            const sf::Vertex ray[]{sf::Vertex(center, sf::Color(60, 255, 155, 12)),
                sf::Vertex({center.x + static_cast<float>(std::cos(angle) * radius),
                            center.y + static_cast<float>(std::sin(angle) * radius)},
                           sf::Color(60, 255, 155, static_cast<sf::Uint8>(35 + (14 - i) * 8)))};
            window.draw(ray, 2, sf::Lines, sf::BlendAdd);
        }

        // Наносим станцию, корабли, цели и боеприпасы
        if (simulation_state.station().current_system_id == simulation_state.active_star_system_id_value()) {
            draw_radar_blip(simulation_state.station().body.position, 5.0f, sf::Color(180, 130, 255));

            for (const auto& port : simulation_state.station().ports) {
                if (port.occupied_ship) {
                    draw_radar_blip(
                        simulation_state.station().world_point(port.local_position),
                        2.0f,
                        sf::Color(255, 165, 65)
                    );
                }
            }
        }
        for (const auto& ship : simulation_state.spacecrafts()) {
            if (ship.current_system_id == simulation_state.active_star_system_id_value()
                && ship.id != simulation_state.active_spacecraft_id_value()) {
                draw_radar_blip(ship.body.position, 3.4f, sf::Color(105, 225, 255));
            }
        }
        for (const auto& asteroid : simulation_state.asteroids()) {
            if (asteroid.current_system_id != simulation_state.active_star_system_id_value()) {
                continue;
            }

            const bool selected = simulation_state.selected_target() == asteroid.id;
            const sf::Color color = selected ? sf::Color(255, 75, 70)
                : asteroid.motion == sim::AsteroidMotion::Static ? sf::Color(155, 180, 165)
                : asteroid.motion == sim::AsteroidMotion::Inertial ? sf::Color(255, 180, 75)
                : sf::Color(75, 210, 235);
            draw_radar_blip(asteroid.body.position, selected ? 3.7f : 2.1f, color);
        }
        for (const auto& missile : simulation_state.missiles()) {
            if (missile.current_system_id != simulation_state.active_star_system_id_value()) {
                continue;
            }

            draw_radar_blip(missile.body.position, 1.8f, sf::Color(90, 230, 255));
        }
        for (const auto& projectile : simulation_state.projectiles()) {
            if (projectile.current_system_id != simulation_state.active_star_system_id_value()) {
                continue;
            }

            draw_radar_blip(projectile.body.position, 1.3f, sf::Color(235, 250, 255));
        }
        sf::ConvexShape own(3);
        own.setPoint(0, {center.x + 7.0f * ui_scale(), center.y});
        own.setPoint(1, {center.x - 5.0f * ui_scale(), center.y - 5.0f * ui_scale()});
        own.setPoint(2, {center.x - 5.0f * ui_scale(), center.y + 5.0f * ui_scale()});
        own.setFillColor(sf::Color(120, 255, 185));
        window.draw(own);
        draw_text("РЛС " + fixed(simulation_state.active_spacecraft().radar_range / 1'000.0, 0)
                 + " км", bounds.left + 9.0f * ui_scale(), bounds.top + 7.0f * ui_scale(),
                 14.0f * ui_scale(), sf::Color(120, 245, 180));
    }

    // Возвращает имя режима камеры
    std::string camera_label() const {
        if (camera.mode == CameraMode::FollowShip) return "КОРАБЛЬ";
        if (camera.mode == CameraMode::FollowStation) return "СТАНЦИЯ";
        if (camera.mode == CameraMode::FollowMissile) return "РАКЕТА";
        if (camera.mode == CameraMode::StrategicMap
            && strategic_map_level == StrategicMapLevel::StarSystem) return "СИСТЕМА";
        if (camera.mode == CameraMode::StrategicMap
            && strategic_map_level == StrategicMapLevel::Galaxy) return "ГАЛАКТИКА";
        if (camera.mode == CameraMode::StrategicMap) return "ВСЕЛЕННАЯ";
        return "СВОБОДНАЯ";
    }

    // Рисует телеметрию станции
    void draw_station_hud() {
        const sim::OrbitalStation& station = simulation_state.station();
        const sim::StationTelemetry& telemetry = simulation_state.station_telemetry_value();
        const sim::Spacecraft& active_ship = simulation_state.active_spacecraft();
        const float scale = ui_scale();
        const float x = 12.0f * scale;
        const float y = 12.0f * scale;
        const float width = 445.0f * scale;
        const float height = 279.0f * scale;

        draw_panel(x, y, width, height, sf::Color(9, 15, 28, 225));

        const auto line = [&](const std::string& text, int index, sf::Color color) {
            draw_text(text, x + 12.0f * scale, y + (10.0f + index * 23.0f) * scale, 15.0f * scale, color);
        };

        line("ОРБИТАЛЬНАЯ СТАНЦИЯ — КАМЕРА [O]", 0, sf::Color(120, 225, 255));
        line("Масса комплекса: " + fixed(station.body.mass / 1.0e9, 3) + " млн т", 1, sf::Color(210, 220, 235));
        line("Топливо коррекции: " + fixed(station.stationkeeping_fuel_mass / 1.0e9, 3) + " млн т", 2, sf::Color(210, 220, 235));
        line("Абсолютная скорость: " + fixed(station.body.velocity.length(), 2) + " м/с", 3, sf::Color(210, 220, 235));
        line("Угол / ω: " + fixed(station.body.angle * 180.0 / sim::constants::pi, 3) + "° / "
            + fixed(station.body.angular_velocity * 180.0  / sim::constants::pi, 4) + "°/с", 4, sf::Color(210, 220, 235));
        line("Stationkeeping: "
             + std::string(stationkeeping_name(telemetry.stationkeeping_state)),
             5, telemetry.stationkeeping_state == sim::StationkeepingState::Correcting
             ? sf::Color(255, 210, 90) : sf::Color(120, 235, 155));
        line("Орбита a/e: " + fixed(telemetry.orbit.semi_major_axis / 1.0e3, 3)
             + " км / " + fixed(telemetry.orbit.eccentricity, 8),
             6, sf::Color(210, 220, 235));
        line("Стабилизация: " + engineering(
                 telemetry.attitude_control_torque, "N·m"
             ) + " / " + fixed(telemetry.attitude_control_mass_flow, 3)
             + " кг/с", 7, sf::Color(180, 205, 235));
        line("Активный корабль: " + std::string(class_name(active_ship.spacecraft_class)),
             8, sf::Color(165, 185, 210));
        line("Home — корабль, Tab — сменить управление, K — коррекция",
             9, sf::Color(155, 175, 200));

        if (diagnostics_visible) draw_diagnostics();
        if (help_visible) draw_help();
        if (paused) draw_centered("ПАУЗА", sf::Color(255, 220, 90));
        if (!active_ship.alive()) {
            draw_centered("КОРАБЛЬ УНИЧТОЖЕН — TAB ИЛИ R", sf::Color(255, 85, 65));
        }

        if (status_timer > 0.0) {
            draw_text(
                status_message,
                x + width + 12.0f * scale,
                y,
                16.0f * scale,
                sf::Color(255, 215, 95)
            );
        }
    }

    // Рисует HUD корабля
    void draw_hud() {
        if (camera.mode == CameraMode::FollowStation) {
            draw_station_hud();
            return;
        }

        const auto& ship = simulation_state.active_spacecraft();
        const float scale = ui_scale();
        const float x = 12.0f * scale;
        const float y = 12.0f * scale;
        const float width = 430.0f * scale;
        const float height = 370.0f * scale;
        draw_panel(x, y, width, height, sf::Color(9, 15, 28, 225));
        const auto line = [&](const std::string& text, int index, sf::Color color = sf::Color(210, 220, 235)) {
            draw_text(text, x + 12.0f * scale, y + (10.0f + index * 23.0f) * scale,
                     15.0f * scale, color);
        };
        line(std::string(class_name(ship.spacecraft_class)) + "  [TAB]", 0, sf::Color(105, 215, 255));
        line("HP: " + fixed(ship.hit_points, 0) + " / " + fixed(ship.maximum_hit_points, 0), 1,
             ship.hit_points > ship.maximum_hit_points * 0.3 ? sf::Color(130, 235, 145)
                                                          : sf::Color(255, 90, 90));
        line("Масса: " + fixed(ship.total_mass() / 1000.0, 2) + " т", 2);
        line("Топливо: " + fixed(ship.fuel_mass / 1000.0, 2) + " / "
             + fixed(ship.maximum_fuel_mass / 1000.0, 2) + " т", 3);
        const double displayed_speed = ship.body.velocity.length();
        const sim::Vec2 circular_velocity = simulation_state.circular_orbit_velocity_at(
            ship.body.position
        );
        const double circular_speed = circular_velocity.length();
        const double circular_error = (
            ship.body.velocity - circular_velocity
        ).length();
        line("Абсолютная скорость: " + fixed(displayed_speed, 1) + " м/с", 4);
        line("Боезапас: STD " + std::to_string(ship.standard_ammo)
             + "  HOM " + std::to_string(ship.homing_ammo)
             + (ship.spacecraft_class != sim::SpacecraftClass::Interceptor
                ? "  RG " + std::to_string(ship.railgun_ammo) : ""), 5);
        line(std::string("Оружие [1/2/3]: ") + weapon_name(ship.selected_weapon), 6,
             ship.selected_weapon == sim::WeaponType::Railgun ? sf::Color(170, 220, 255)
             : ship.selected_weapon == sim::WeaponType::HomingMissile ? sf::Color(65, 235, 255)
                                                                      : sf::Color(255, 205, 75));
        std::string target = "Цель: нет";
        if (simulation_state.selected_target()) target = "Цель #" + std::to_string(*simulation_state.selected_target())
            + "  " + fixed(simulation_state.selected_target_distance() / 1000.0, 2) + " км  "
            + (simulation_state.selected_target_in_range() ? "LOCKED" : "OUT OF RANGE");
        line(target, 7, simulation_state.selected_target_in_range() ? sf::Color(70, 225, 255)
                                                            : sf::Color(180, 175, 160));
        const sim::DockingSolution docking = simulation_state.docking_solution();
        if (ship.docked()) {
            line("СТЫКОВКА: ЗАФИКСИРОВАН", 8, sf::Color(80, 245, 135));
        } else if (docking.has_port) {
            const bool capture_zone = docking.distance <= 250.0
                && docking.relative_speed <= 25.0
                && docking.relative_angular_speed <= 20.0
                    * sim::constants::pi / 180.0
                && docking.orientation_error <= 75.0 * sim::constants::pi / 180.0;
            std::string docking_text = "Док " + std::to_string(docking.port_id)
                + ": D " + fixed(docking.distance, 0) + "м  V "
                + fixed(docking.relative_speed, 1) + "  A "
                + fixed(docking.orientation_error * 180.0 / sim::constants::pi, 1)
                + "°  ω " + fixed(docking.relative_angular_speed * 180.0
                / sim::constants::pi, 1) + "°/с";
            if (ship.docking_assist_port) docking_text += "  SOFT CAPTURE";
            else if (capture_zone) docking_text += "  [F] ЗАХВАТ";
            line(docking_text, 8, docking.can_dock ? sf::Color(80, 245, 135)
                : capture_zone ? sf::Color(80, 220, 255) : sf::Color(245, 195, 75));
        } else line("Совместимый свободный док: нет", 8);
        line("Vкруг: " + fixed(circular_speed, 1) + " м/с  Δv: "
             + fixed(circular_error, 2) + " м/с", 9);
        line("Warp: " + fixed(time_warp_values[time_warp_index], 2) + "x  T: "
             + fixed(simulation_state.time(), 1) + " с", 10,
             sf::Color(120, 225, 255));
        const auto warp_duration = [&]() {
            if (ship.warp_drive.state == sim::WarpState::Preparing) return ship.warp_drive.preparation_duration;
            if (ship.warp_drive.state == sim::WarpState::Opening) return ship.warp_drive.opening_duration;
            if (ship.warp_drive.state == sim::WarpState::Transit) return ship.warp_drive.transit_duration;
            if (ship.warp_drive.state == sim::WarpState::Exiting) return ship.warp_drive.exit_duration;
            if (ship.warp_drive.state == sim::WarpState::Cooldown) return ship.warp_drive.cooldown_duration;
            return 1.0;
        };
        const double warp_progress = ship.warp_drive.active()
            ? 100.0 * sim::clamp(ship.warp_drive.state_timer / warp_duration(), 0.0, 1.0)
            : 0.0;
        const std::string warp_text = ship.warp_drive.active()
            ? "Варп-прыжок: " + std::string(warp_state_name(ship.warp_drive.state))
                + " " + fixed(warp_progress, 0) + "%"
            : "Варп-прыжок: IDLE";
        line(warp_text, 11,
             ship.warp_drive.active() ? sf::Color(95, 235, 255) : sf::Color(160, 175, 190));
        line("Камера: " + camera_label() + "  Счёт: "
             + std::to_string(simulation_state.score()), 12);
        line("W/Q/E тяга, S реверс, Space огонь, F стыковка, K коррекция", 13,
             sf::Color(155, 175, 200));
        line("Home корабль, O станция, C камера, V система, B карта, H помощь", 14,
             sf::Color(155, 175, 200));

        if (diagnostics_visible) draw_diagnostics();
        if (help_visible) draw_help();
        if (paused) draw_centered("ПАУЗА", sf::Color(255, 220, 90));
        if (!ship.alive()) draw_centered("КОРАБЛЬ УНИЧТОЖЕН — TAB ИЛИ R",
                                        sf::Color(255, 85, 65));
        if (status_timer > 0.0) {
            draw_text(status_message, x + width + 12.0f * scale, y, 16.0f * scale,
                     sf::Color(255, 215, 95));
        }
    }

    // Рисует панель диагностики
    void draw_diagnostics() {
        const float scale = ui_scale();
        const float width = 430.0f * scale;
        const float x = window.getSize().x - width - 12.0f * scale;
        const float y = 322.0f * scale;
        draw_panel(x, y, width, 350.0f * scale, sf::Color(8, 14, 27, 230));
        const auto& t = simulation_state.telemetry();
        const auto& st = simulation_state.station_telemetry_value();
        const double stationkeeping_acceleration = st.stationkeeping_force.length()
            / std::max(simulation_state.station().body.mass, 1.0);
        const std::uint32_t system_id = simulation_state.active_star_system_id_value();
        const std::size_t asteroid_count = static_cast<std::size_t>(std::count_if(
            simulation_state.asteroids().begin(),
            simulation_state.asteroids().end(),
            [system_id](const sim::Asteroid& asteroid) {
                return asteroid.current_system_id == system_id;
            }
        ));
        const std::size_t projectile_count = static_cast<std::size_t>(std::count_if(
            simulation_state.projectiles().begin(),
            simulation_state.projectiles().end(),
            [system_id](const sim::Projectile& projectile) {
                return projectile.current_system_id == system_id;
            }
        ));
        const std::array<std::string, 12> lines{{
            "F1 — ДИАГНОСТИКА",
            "Сила: " + engineering(t.net_force.length(), "N"),
            "Ускорение: " + fixed(t.acceleration.length(), 5) + " м/с²",
            "Момент: " + engineering(t.net_torque, "N·m"),
            "Тяга W/Q/E/S: " + fixed(t.central_thrust / 1000.0, 0) + "/"
                + fixed(t.left_thrust / 1000.0, 0) + "/" + fixed(t.right_thrust / 1000.0, 0)
                + "/" + fixed(t.retro_thrust / 1000.0, 0) + " кН",
            "Δg Сатурн/Пан: " + fixed(t.saturn_acceleration.length(), 7) + " / "
                + fixed(t.pan_acceleration.length(), 10) + " м/с²",
            "Stationkeeping: " + std::string(stationkeeping_name(st.stationkeeping_state))
                + "  a=" + fixed(stationkeeping_acceleration, 6) + " м/с²",
            "Тяга/расход: " + engineering(st.stationkeeping_force.length(), "N")
                + " / " + fixed(st.stationkeeping_mass_flow, 3) + " кг/с",
            "Ориентация: " + engineering(st.attitude_control_torque, "N·m")
                + " / " + fixed(st.attitude_control_mass_flow, 3) + " кг/с",
            "Топливо коррекции: "
                + fixed(simulation_state.station().stationkeeping_fuel_mass / 1.0e6, 2)
                + " тыс. т",
            "Орбита a/e: " + fixed(st.orbit.semi_major_axis / 1.0e3, 3)
                + " км / " + fixed(st.orbit.eccentricity, 8),
            "Объекты A/M/P: " + std::to_string(asteroid_count) + "/"
                + std::to_string(active_system_missile_count()) + "/"
                + std::to_string(projectile_count) + "  FPS " + fixed(frames_per_second, 0)
        }};
        for (std::size_t i = 0; i < lines.size(); ++i) {
            draw_text(lines[i], x + 12.0f * scale, y + (8.0f + i * 25.0f) * scale,
                     14.0f * scale, i == 0 ? sf::Color(110, 215, 255)
                                                               : sf::Color(205, 215, 230));
        }
    }

    // Рисует памятку по управлению
    void draw_help() {
        const float scale = ui_scale();
        const float width = 690.0f * scale;
        const float height = 345.0f * scale;
        const float x = (window.getSize().x - width) * 0.5f;
        const float y = (window.getSize().y - height) * 0.5f;
        draw_panel(x, y, width, height, sf::Color(6, 12, 24, 245));
        const std::array<std::string, 12> lines{{
            "УПРАВЛЕНИЕ", "W — основные; Q/E — боковые; S — слабый реверс тех же кормовых двигателей",
            "A/D — отклонение центрального сопла перехватчика или линкора",
            "1/2/3 — STD/HOMING/RAILGUN; Space — огонь",
            "ЛКМ — цель; цель можно выбрать непосредственно на РЛС",
            "Tab — сменить корабль; войдите кормой в коридор и F — мягкий захват",
            "Home — корабль; O — станция; C — свободная камера",
            "ПКМ/стрелки — перемещение; колесо — масштаб; Ctrl+колесо — быстрый масштаб",
            "V — карта системы; B — стратегическая карта; ЛКМ по маяку или системе — варианты",
            ",/. или Numpad -/+ — warp 0.25x/1x/5x/20x/100x",
            "K — stationkeeping; P — пауза; R — seed; N — новая сцена",
            "F1 — телеметрия; H — закрыть помощь"
        }};
        for (std::size_t i = 0; i < lines.size(); ++i) {
            draw_text(lines[i], x + 16.0f * scale, y + (10.0f + i * 26.0f) * scale,
                     (i == 0 ? 19.0f : 14.0f) * scale,
                     i == 0 ? sf::Color(105, 215, 255) : sf::Color(205, 215, 230));
        }
    }

    // Рисует сообщение по центру
    void draw_centered(const std::string& text, sf::Color color) {
        if (!font_loaded) return;
        sf::Text drawable;
        drawable.setFont(font);
        drawable.setString(utf8(text));
        drawable.setCharacterSize(static_cast<unsigned>(26 * ui_scale()));
        drawable.setFillColor(color);
        const sf::FloatRect bounds = drawable.getLocalBounds();
        const sf::Vector2f center = screen_center();
        drawable.setPosition(center.x - bounds.width * 0.5f, center.y - 50.0f);
        window.draw(drawable);
    }

    // Возвращает границы панели ракет
    sf::FloatRect missile_panel_bounds() const {
        const float scale = ui_scale();
        const float width = 450.0f * scale;
        const float height = (42.0f + 24.0f * active_system_missile_count()) * scale;
        const float target_x = window.getSize().x - width - 12.0f * scale;
        const float x = target_x + static_cast<float>((1.0 - missile_panel_open) * (width + 20.0));
        const float y = std::max(320.0f * scale, window.getSize().y - height - 18.0f * scale);
        return {x, y, width, height};
    }

    // Переключает камеру на выбранную ракету
    bool handle_missile_panel_click(sf::Vector2i mouse) {
        if (missile_panel_open < 0.55 || active_system_missile_count() == 0) return false;
        const sf::FloatRect bounds = missile_panel_bounds();
        const sf::Vector2f point(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
        if (!bounds.contains(point)) return false;
        const int row = static_cast<int>((point.y - bounds.top - 40.0f * ui_scale())
                                         / (24.0f * ui_scale()));
        if (row >= 0) {
            const std::size_t missile_index = static_cast<std::size_t>(row);

            if (const sim::Missile* missile = active_system_missile_at(missile_index)) {
                camera.follow_missile(missile->id, missile->body.position);
            }
        }
        return true;
    }

    // Рисует панель активных ракет
    void draw_missile_panel() {
        const std::size_t missile_count = active_system_missile_count();

        if (missile_panel_open <= 0.01 || missile_count == 0) return;
        const float scale = ui_scale();
        const sf::FloatRect bounds = missile_panel_bounds();
        draw_panel(bounds.left, bounds.top, bounds.width, bounds.height, sf::Color(8, 15, 28, 235));
        draw_text("АКТИВНЫЕ РАКЕТЫ [M]", bounds.left + 10.0f * scale,
                 bounds.top + 8.0f * scale, 15.0f * scale,
                 sf::Color(95, 220, 255));
        for (std::size_t i = 0; i < missile_count; ++i) {
            const sim::Missile* missile_pointer = active_system_missile_at(i);

            if (!missile_pointer) {
                continue;
            }

            const sim::Missile& missile = *missile_pointer;
            const float y = bounds.top + (40.0f + i * 24.0f) * scale;
            const double initial_fuel = std::max(missile.initial_fuel_mass, 1e-9);
            const std::string state = missile.guidance_state == sim::GuidanceState::Tracking ? "TRACKING"
                : missile.guidance_state == sim::GuidanceState::Lost ? "LOST"
                : missile.actual_thrust > 0.0 ? "BOOST" : "BALLISTIC";
            const std::string line = "#" + std::to_string(missile.id)
                + (missile.type == sim::MissileType::Homing ? " HOM" : " STD")
                + " F:" + fixed(100.0 * missile.fuel_mass / initial_fuel, 0) + "% V:"
                + fixed(missile.body.velocity.length(), 0) + " T:" + fixed(missile.age, 1)
                + " ->" + (missile.target ? std::to_string(*missile.target) : "-") + " " + state;
            draw_text(line, bounds.left + 9.0f * scale, y,
                     12.0f * scale, sf::Color(205, 220, 230));
        }
    }

    void draw_route_preview_panel() {
        if (!route_preview_active()) {
            return;
        }

        const float scale = ui_scale();
        const sf::FloatRect bounds = route_preview_panel_bounds();
        const float width = bounds.width;
        const float height = bounds.height;
        const float x = bounds.left;
        const float y = bounds.top;

        draw_panel(x, y, width, height, sf::Color(8, 15, 28, 238));
        draw_text(
            "ВАРП-МАРШРУТЫ  Enter запуск  Esc отмена",
            x + 12.0f * scale,
            y + 10.0f * scale,
            14.0f * scale,
            sf::Color(95, 225, 255)
        );

        if (pending_target_beacon) {
            draw_text(
                "Цель: " + beacon_short_name(*pending_target_beacon),
                x + 12.0f * scale,
                y + 33.0f * scale,
                12.0f * scale,
                sf::Color(190, 215, 230)
            );
        }

        for (std::size_t index = 0; index < pending_routes.size(); index++) {
            const sim::Route& route = pending_routes[index];
            const float row_y = y + (58.0f + 58.0f * index) * scale;
            const bool selected = index == selected_pending_route;
            const sf::Color color = selected
                ? sf::Color(105, 245, 255)
                : sf::Color(185, 205, 220);

            if (selected) {
                sf::RectangleShape selection({width - 20.0f * scale, 48.0f * scale});

                selection.setPosition(x + 10.0f * scale, row_y - 4.0f * scale);
                selection.setFillColor(sf::Color(30, 95, 120, 95));
                selection.setOutlineThickness(1.0f);
                selection.setOutlineColor(sf::Color(95, 225, 255, 180));
                window.draw(selection);
            }

            draw_text(
                std::to_string(index + 1) + ". " + route_kind_text(route)
                    + "  T:" + fixed(route.total_estimated_time, 1)
                    + "  R:" + fixed(route.total_risk, 2),
                x + 17.0f * scale,
                row_y,
                12.0f * scale,
                color
            );
            draw_text(
                route_path_text(route),
                x + 17.0f * scale,
                row_y + 22.0f * scale,
                11.0f * scale,
                selected ? sf::Color(210, 245, 255) : sf::Color(150, 170, 190)
            );
        }
    }

    sf::RenderWindow window;
    sim::Simulation simulation_state;
    CameraController camera;
    std::filesystem::path executable_directory;
    sf::Font font;
    sf::Texture interceptor_texture;
    sf::Texture cruiser_texture;
    sf::Texture battleship_texture;
    sf::Texture station_texture;
    sf::Texture standard_missile_texture;
    sf::Texture homing_missile_texture;
    sf::Texture heavy_standard_missile_texture;
    sf::Texture heavy_homing_missile_texture;
    bool font_loaded{false};
    bool interceptor_loaded{false};
    bool cruiser_loaded{false};
    bool battleship_loaded{false};
    bool station_loaded{false};
    bool standard_missile_loaded{false};
    bool homing_missile_loaded{false};
    bool heavy_standard_missile_loaded{false};
    bool heavy_homing_missile_loaded{false};
    bool paused{false};
    bool diagnostics_visible{false};
    bool help_visible{false};
    bool dragging_camera{false};
    bool missile_panel_hidden{false};
    sf::Vector2i last_mouse_position{};
    double zoom{1.0};
    const double minimum_zoom{5.0e-11};
    const double maximum_zoom{60.0};
    const std::array<double, 5> time_warp_values{{0.25, 1.0, 5.0, 20.0, 100.0}};
    std::size_t time_warp_index{1};
    const int maximum_steps_per_frame{900};
    double visual_time{0.0};
    double frames_per_second{0.0};
    double status_timer{0.0};
    double missile_panel_open{0.0};
    std::string status_message;
    std::vector<sim::Route> pending_routes;
    std::optional<std::uint32_t> pending_target_beacon;
    std::size_t selected_pending_route{0};
    StrategicMapLevel strategic_map_level{StrategicMapLevel::StarSystem};
    std::uint32_t strategic_system_id{0};
    std::uint32_t strategic_galaxy_id{0};
    std::uint32_t observed_active_system_id{0};
    std::vector<Star> stars;
    std::vector<EffectParticle> particles;
    std::mt19937 effect_random{0x51A7u};
    std::uniform_real_distribution<double> effect_unit{0.0, 1.0};
    std::uniform_real_distribution<double> effect_angle{0.0, 2.0 * sim::constants::pi};
};

// Запускает приложение и обрабатывает ошибки
int main(int argument_count, char* arguments[]) {
    try {
        const std::filesystem::path executable_path = argument_count > 0
            ? arguments[0]
            : "space_sim";
        Application application(executable_path);
        return application.run();
    } catch (const std::exception& error) {
        std::cerr << "Fatal error: " << error.what() << '\n';
        return 1;
    }
}
