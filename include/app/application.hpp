#pragma once

#include "app/interaction.hpp"
#include "app/camera_controller.hpp"
#include "sim/simulation.hpp"
#include "sim/world/frontier.hpp"

#include <SFML/Graphics.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace sim { class AgentSimulation; struct DeliveryOrder; }

class Application {
    friend struct ApplicationTransitTest;
public:
    Application(const std::filesystem::path& executable_path, sim::Frontier& session);
    ~Application();

    int run();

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
        std::uint32_t beacon{};
        std::uint32_t station{};
        std::string_view icon{};
    };

    struct BeaconLabel {
        sf::FloatRect bounds;
        std::uint32_t beacon;
        std::uint32_t station;
    };
    std::vector<BeaconLabel> beacon_labels;
    void draw_system_labels(std::vector<LabelCandidate>& labels, std::vector<sf::FloatRect>& occupied);

    // Общие функции форматирования
    static sf::String utf8(const std::string& value);
    static std::string fixed(double value, int precision = 1);
    static std::string engineering(double value, const char* unit);
    static const char* weapon_name(sim::WeaponType weapon);
    std::string ship_label(const sim::SpacecraftRead& ship) const;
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
    void open_strategy_map(std::optional<std::uint32_t> galaxy_id = {});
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
    sim::ControlState flight_keys{};
    void update_flight_keys(const sf::Event& event);
    sim::ControlState read_controls() const;
    void process_events();
    sf::FloatRect jump_button_bounds() const;
    sf::FloatRect route_preview_cancel_bounds() const;
    sf::FloatRect route_preview_panel_bounds() const;
    sf::FloatRect route_preview_option_bounds(std::size_t index) const;
    sf::FloatRect route_preview_confirm_bounds() const;
    bool handle_route_preview_panel_click(sf::Vector2i mouse);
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
    bool player_owns_active_ship() const;
    void draw_pilot_ui();
    void draw_observer_ui();
    bool handle_observer_key(sf::Keyboard::Key key);
    bool handle_observer_click(sf::Vector2i mouse);
    void update_observer_camera();
    app::AgentRoster roster;
    void refresh_roster();
    void handle_roster_key(sf::Keyboard::Key key);
    void handle_roster_text(sf::Uint32 code);
    void handle_roster_click(sf::Vector2f point);
    void select_roster_row(std::size_t index);
    sf::FloatRect strategy_panel_bounds() const;
    void draw_strategy_orders();
    std::vector<std::uint32_t> system_depots() const;
    std::optional<std::uint32_t> inspected_depot() const;
    void inspect_system_action(unsigned action);
    void adjust_order_amount(bool increase);
    void refresh_strategy_draft();
    void cycle_strategy_field(unsigned field, int direction);
    void confirm_strategy_order();
    void cancel_strategy_order();
    const sim::DeliveryOrder* selected_strategy_receipt() const;
    bool handle_strategy_key(sf::Keyboard::Key key);
    bool handle_strategy_click(sf::Vector2f point);
    app::StrategyState strategy;

    struct StormEditor {
        bool open{};
        bool sudden{};
        bool moving{};
        int radius{18};
        int peak{100};
        int duration{90};
        std::vector<std::uint32_t> created;
        std::vector<std::pair<sf::Vector2f, graph::EdgeId>> corridors;
    } weather_editor;

    bool storm_key(sf::Keyboard::Key key);
    void place_storm(sf::Vector2i mouse);
    void draw_storm_controls();
    void draw_front(sf::Vector2f center, float radius, double strength, bool warning);
    void draw_transit(const sim::SpacecraftRead& ship);
    sf::Shader tunnel;
    bool tunnel_ready{};
    bool tunnel_attempted{};
    app::NavigationState navigation;
    enum class ObserverMode {
        Off,
        Sandbox,
        Strategy
    };
    void set_observer_mode(ObserverMode requested, std::optional<std::uint32_t> target = {});
    void follow_object(std::uint32_t id);
    void draw_station_observer(const sim::OrbitalStationRead& station, float scale);
    ObserverMode observer_mode{ObserverMode::Off};
    std::optional<std::uint32_t> observed_object;
    std::optional<std::size_t> plan_offset;
    std::size_t last_plan_cursor{};
    sf::FloatRect observer_panel;
    sf::FloatRect agent_panel;
    void draw_navigation_ui();
    void draw_route_focus();
    void fit_navigation_route();
    bool handle_navigation_key(sf::Keyboard::Key key);
    bool handle_navigation_text(sf::Uint32 value);
    bool handle_navigation_click(sf::Vector2i mouse);
    void preview_beacon(std::uint32_t beacon, bool free_warp);
    void select_navigation_match(const app::NavigationMatch& match);

    void render();
    void draw_frame();
    void draw_stars();
    enum class SkyLayer { Background, Galaxy, Star, World, Storm };
    sf::Shader sky_shader;
    sf::Texture noise_texture;
    bool sky_ready{};
    sf::VertexArray star_points{sf::Points};
    void prepare_sky();
    void draw_sky_layer(SkyLayer layer, sf::Vector2f center, float radius, float seed, float strength,
                        sf::Color tint = sf::Color::White, sf::Vector2f light = {});
    float draw_globe(const sim::WorldSystem& system, const sim::CelestialRead& body);
    void draw_light(sf::Vector2f center, float radius, sf::Color color);
    bool panels_hidden{};
    bool session_click(sf::Vector2i mouse);
    sf::FloatRect scale_bar() const;
    void focus_scale(int level);
    void update_focus(double dt);
    struct FocusMove {
        sim::Vec2 start;
        sim::Vec2 destination;
        double from_zoom;
        double to_zoom;
        double elapsed;
        double duration;
        int level;
        std::optional<std::uint32_t> target;
    };
    std::optional<FocusMove> focus_move;
    std::optional<std::uint32_t> focus_subject;
    int requested_scale{-1};
    bool detached{};
    void begin_focus(int level, int from);
    void cancel_focus();
    int current_scale() const;
    bool previous_transit{};
    static std::string clock_text(travel::Tick tick);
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
    void draw_orbital_regions(const sim::WorldSystem& system);
    void draw_celestial_bodies();
    void draw_body_orbit(const sim::WorldSystem& system, const sim::CelestialRead& body);
    std::string beacon_short_name(std::uint32_t beacon_id) const;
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
    void draw_deposits(const sim::WorldSystem& system, std::vector<LabelCandidate>& labels);
    bool draw_object(std::string_view name, sf::Vector2f center, float pixels,
                      sf::Color tint = sf::Color::White);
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
    bool has_artwork(std::uint32_t id) const;
    void draw_engine_effects(const sim::SpacecraftRead& ship, bool detailed_sprite);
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
    void draw_diagnostics();
    void draw_help();
    sf::FloatRect missile_panel_bounds() const;
    void draw_missile_panel();
    void draw_route_preview_panel();

    sf::RenderWindow window;
    sim::Frontier& game;
    sim::Simulation& simulation_state;
    CameraController camera;
    std::filesystem::path executable_directory;
    sf::Font font;
    sf::Texture hull_texture;
    sf::Texture station_texture;
    std::map<std::string, sf::Texture, std::less<>> object_textures;
    sf::Texture standard_missile_texture;
    sf::Texture homing_missile_texture;
    bool font_loaded{false};
    bool hull_loaded{};
    bool station_loaded{};
    bool standard_missile_loaded{false};
    bool homing_missile_loaded{false};
    bool paused{false};
    bool diagnostics_visible{false};
    bool help_visible{false};
    bool dragging_camera{false};
    bool missile_panel_hidden{false};
    sf::Vector2i last_mouse_position{};
    sf::Vector2i zoom_anchor{};
    sf::Texture chart_frame;
    double chart_fade_until{};
    bool chart_ready{};
    void blend_charts(bool warp_active);
    sf::FloatRect session_tabs() const;
    void draw_session_bar();
    const std::array<double, 5> time_warp_values{{0.25, 1.0, 5.0, 20.0, 100.0}};
    std::size_t time_warp_index{1};
    const int maximum_steps_per_frame{900};
    double visual_time{0.0};
    double frames_per_second{0.0};
    double status_timer{0.0};
    double missile_panel_open{0.0};
    std::string status_message;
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
