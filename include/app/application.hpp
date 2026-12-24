#pragma once

#include "app/camera_controller.hpp"
#include "app/presentation_profile.hpp"
#include "sim/simulation.hpp"
#include "app/game_session.hpp"

#include <SFML/Graphics.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <memory>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

namespace sim { class AgentSimulation; struct DeliveryOrder; }

class Application {
    friend struct ApplicationTransitTest;
public:
    Application(const std::filesystem::path& executable_path, app::PresentationProfile presentation,
                std::unique_ptr<sim::Frontier> session = {});
    ~Application();

    int run(bool civilian_session = false, bool smoke = false);
    int run_travel_demo();
    int run_factions_demo();
    int run_strategy_demo();
    int run_strategy_session();
    int run_world_demo(const std::filesystem::path& catalog_path);
    int run_agents_demo(bool scale = false, bool pan = false);
    int run_populated_scale_demo();

private:
    enum class StrategicMapLevel {
        StarSystem,
        Galaxy,
        Universe
    };

    struct Star {
        float x;
        float y;
        float brightness;
    };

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

    // Общие функции форматирования
    static sf::String utf8(const std::string& value);
    static std::string fixed(double value, int precision = 1);
    static std::string engineering(double value, const char* unit);
    static const char* weapon_name(sim::WeaponType weapon);
    static const char* class_name(sim::SpacecraftClass type);
    static const char* stationkeeping_name(sim::StationkeepingState state);
    static const char* warp_state_name(sim::WarpState state);

    // Ресурсы и эффекты
    bool load_texture(sf::Texture& texture, const std::string& name);
    void load_assets();
    void create_stars();
    void spawn_burst(
        const sim::SimulationEvent& event,
        int count,
        sf::Color color,
        double speed,
        double lifetime,
        double size
    );
    void update_effects(double dt);

    // Камера и преобразование координат
    float ui_scale() const;
    sf::Vector2f screen_center() const;
    sf::Vector2f world_to_screen(const sim::Vec2& point) const;
    sim::Vec2 screen_to_world(sf::Vector2i point) const;
    double visible_world_radius() const;
    bool strategic_map_visible() const;
    const sim::WorldSystem* strategic_system() const;
    const sim::WorldGalaxy* strategic_galaxy() const;
    bool view_has_decoration() const;
    std::size_t active_system_missile_count() const;
    const sim::MissileRead* active_system_missile_at(std::size_t requested_index) const;
    bool is_interstellar_beacon(const sim::BeaconRead& beacon) const;
    void follow_ship();
    void return_to_ship();
    sim::Vec2 system_map_center(const sim::WorldSystem& system) const;
    double system_map_zoom(const sim::WorldSystem& system) const;
    sim::Vec2 galaxy_map_center(const sim::WorldGalaxy& galaxy) const;
    double galaxy_map_zoom(const sim::WorldGalaxy& galaxy) const;
    sim::Vec2 universe_map_center() const;
    double universe_map_zoom() const;
    void open_system_map(std::uint32_t system_id, bool fit_view = true);
    double local_entry_zoom() const;
    double local_exit_zoom() const;
    bool tactical_beacons_visible() const;
    void enter_local_view_from_system_map();
    void open_strategy_map();
    void open_galaxy_map(
        std::uint32_t galaxy_id,
        std::optional<sim::Vec2> forced_center = std::nullopt
    );
    void open_universe_map(std::optional<sim::Vec2> forced_center = std::nullopt);
    void toggle_local_system_map();
    void toggle_interstellar_map();
    void sync_strategic_map_to_active_ship(StrategicMapLevel preferred_level);
    void sync_strategic_map_after_active_system_change();
    void update_strategic_map_lod(sf::Vector2i focus_screen_point);
    void update_strategic_map_lod();
    void apply_zoom_at_screen_point(double factor, sf::Vector2i screen_point);
    void update_camera(double dt);

    // Ввод и команды интерфейса
    sim::ControlState read_controls() const;
    void process_events();
    bool route_preview_active() const;
    sf::FloatRect route_preview_panel_bounds() const;
    sf::FloatRect route_preview_option_bounds(std::size_t index) const;
    sf::FloatRect route_preview_confirm_bounds() const;
    bool handle_route_preview_panel_click(sf::Vector2i mouse);
    void clear_route_preview();
    void select_pending_route(std::size_t index);
    void confirm_pending_route();
    bool handle_route_preview_key(sf::Keyboard::Key key);
    void handle_key(sf::Keyboard::Key key);
    bool handle_strategic_map_click(sf::Vector2i mouse);
    bool handle_system_map_click(sf::Vector2i mouse);
    bool handle_interstellar_map_click(sf::Vector2i mouse);
    bool handle_radar_click(sf::Vector2i mouse);
    bool handle_missile_panel_click(sf::Vector2i mouse);

    // Общий рендер
    void show_status(const std::string& text);
    void draw_text(
        const std::string& text,
        float x,
        float y,
        float size,
        sf::Color color = sf::Color(210, 220, 235)
    );
    void draw_panel(float x, float y, float width, float height, sf::Color color);
    bool start_civilian_session();
    bool start_strategy_session();
    bool player_owns_active_ship() const;
    void draw_civilian_inspector();
    void draw_pilot_ui();
    void draw_observer_ui();
    bool handle_observer_key(sf::Keyboard::Key key);
    bool handle_observer_click(sf::Vector2i mouse);
    void update_observer_camera();
    sf::FloatRect strategy_panel_bounds() const;
    void draw_strategy_orders();
    void refresh_strategy_draft();
    void cycle_strategy_field(unsigned field, int direction);
    void confirm_strategy_order();
    void cancel_strategy_order();
    const sim::DeliveryOrder* selected_strategy_receipt() const;
    bool handle_strategy_key(sf::Keyboard::Key key);
    bool handle_strategy_click(sf::Vector2f point);
    bool strategy_confirming{};
    std::string strategy_notice;
    std::optional<std::uint32_t> strategy_ship;
    std::optional<std::uint32_t> strategy_source;
    std::optional<std::uint32_t> strategy_destination;
    std::map<std::uint32_t, std::uint64_t> strategy_orders;
    std::map<std::uint32_t, std::uint64_t> strategy_cancellations;
    enum class ObserverMode { Off, Sandbox, Strategy };
    ObserverMode observer_mode{ObserverMode::Off};
    std::optional<std::uint32_t> observed_ship;
    void draw_navigation_ui();
    void draw_route_focus();
    void fit_navigation_route();
    bool handle_navigation_key(sf::Keyboard::Key key);
    bool handle_navigation_text(sf::Uint32 value);
    bool handle_navigation_click(sf::Vector2i mouse);
    void preview_beacon(std::uint32_t beacon, bool free_warp);
    struct NavigationMatch {
        std::uint32_t beacon{};
        std::string label;
        std::optional<std::uint32_t> station;
    };
    std::vector<NavigationMatch> navigation_matches() const;
    void select_navigation_match(const NavigationMatch& match);

    void render();
    void draw_frame();
    void draw_stars();
    void draw_profile_local_details();
    sf::Color body_color(const sim::RgbColor& color, sf::Uint8 alpha = 255) const;

    // Стратегическая карта
    bool route_contains_beacon(const sim::Route& route, std::uint32_t beacon_id) const;
    bool beacon_in_selected_route(std::uint32_t beacon_id) const;
    bool beacon_in_any_preview_route(std::uint32_t beacon_id) const;
    bool beacon_near_active_ship(const sim::BeaconRead& beacon) const;
    int body_label_priority(const sim::CelestialRead& body) const;
    int beacon_label_priority(const sim::BeaconRead& beacon) const;
    bool should_draw_body_label(const sim::CelestialRead& body, float screen_radius) const;
    bool should_draw_beacon_label(
        const sim::BeaconRead& beacon,
        const sf::Vector2f& screen_position
    ) const;
    sf::FloatRect label_bounds(const LabelCandidate& candidate) const;
    void add_label_candidate(
        std::vector<LabelCandidate>& labels,
        const std::string& text,
        sf::Vector2f position,
        float size,
        sf::Color color,
        int priority
    ) const;
    void draw_label_candidates(std::vector<LabelCandidate>& labels);
    void draw_asteroid_belt(const sim::WorldSystem& system, const sim::CelestialRead& belt);
    void draw_celestial_bodies();
    void draw_body_orbit(const sim::WorldSystem& system, const sim::CelestialRead& body);
    bool route_has_edge(
        const sim::Route& route,
        std::uint32_t from_beacon_id,
        std::uint32_t to_beacon_id
    ) const;
    void refresh_session_beacon_labels();
    std::string beacon_short_name(std::uint32_t beacon_id) const;
    std::string route_path_text(const sim::Route& route) const;
    std::string route_kind_text(const sim::Route& route) const;
    sf::Vector2f interstellar_to_screen(const sim::Vec2& point) const;
    sim::Vec2 screen_to_interstellar(sf::Vector2i point) const;
    const sim::BeaconRead* interstellar_beacon_for_system(
        const sim::WorldSystem& system
    ) const;

    void draw_strategic_map();
    void draw_universe_map();
    void draw_interstellar_map();
    void draw_system_map();
    void draw_navigation_beacons();
    void draw_warp_effects();

    // Объекты локального мира
    void draw_texture_sprite(
        const sf::Texture& texture,
        bool loaded,
        const sim::Vec2& position,
        double angle,
        double length,
        double width,
        sf::Color fallback,
        bool preserve_aspect = false,
        sf::Color tint = sf::Color::White
    );
    void draw_stations();
    std::vector<sf::Vector2f> asteroid_points(const sim::AsteroidRead& asteroid) const;
    void draw_asteroids();
    void draw_missiles();
    void draw_projectiles();
    void draw_effect_particles();
    void draw_engine_effects(const sim::SpacecraftRead& ship);
    void draw_spacecrafts();
    void draw_lock_range();

    // Диагностическая геометрия
    void draw_debug_cross(
        const sim::Vec2& position,
        sf::Color color,
        float half_size = 5.0f
    );
    void draw_debug_circle(
        const sim::Vec2& position,
        double world_radius,
        sf::Color color
    );
    void draw_debug_docking_corridors();
    void draw_debug_station_geometry();
    void draw_debug_entity_colliders();
    void draw_debug_arrow(
        const sim::Vec2& origin,
        const sim::Vec2& vector,
        float maximum_length,
        sf::Color color,
        const std::string& label
    );
    void draw_debug_velocity_vectors();
    void draw_debug_world_overlay();

    // HUD и панели
    sf::FloatRect radar_bounds() const;
    std::optional<sf::Vector2f> radar_position(const sim::Vec2& world) const;
    void draw_radar_blip(const sim::Vec2& world, float radius, sf::Color color);
    void draw_radar();
    std::string camera_label() const;
    void draw_station_hud();
    void draw_hud();
    void draw_diagnostics();
    void draw_help();
    void draw_centered(const std::string& text, sf::Color color);
    sf::FloatRect missile_panel_bounds() const;
    void draw_missile_panel();
    void draw_route_preview_panel();

    sf::RenderWindow window;
    app::PresentationProfile presentation;
    std::unordered_map<std::uint32_t, std::string> session_beacon_labels;
    app::GameSession game;
    sim::Simulation& simulation_state;
    CameraController camera;
    std::filesystem::path executable_directory;
    sf::Font font;
    sf::Texture interceptor_texture;
    sf::Texture cruiser_texture;
    sf::Texture battleship_texture;
    sf::Texture station_texture;
    sf::Texture trappist_station_texture;
    sf::Texture andromeda_station_texture;
    sf::Texture standard_missile_texture;
    sf::Texture homing_missile_texture;
    sf::Texture heavy_standard_missile_texture;
    sf::Texture heavy_homing_missile_texture;
    bool font_loaded{false};
    bool interceptor_loaded{false};
    bool cruiser_loaded{false};
    bool battleship_loaded{false};
    bool station_loaded{false};
    bool trappist_station_loaded{false};
    bool andromeda_station_loaded{false};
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
    double zoom_remaining{};
    sf::Vector2i zoom_anchor{};
    sf::Texture chart_frame;
    double chart_fade_until{};
    bool chart_ready{};
    void blend_charts();
    sf::FloatRect session_tabs() const;
    void draw_session_bar();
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
    bool navigation_search_open{};
    bool navigation_faction_layer{};
    bool navigation_links_layer{};
    sf::String navigation_query;
    std::optional<std::uint32_t> navigation_focus_beacon;
    std::optional<std::uint32_t> navigation_focus_station;
    std::optional<sim::Route> navigation_previous_route;
    std::string navigation_refusal;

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
