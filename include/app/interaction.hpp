#pragma once

#include "sim/navigation/route.hpp"
#include "sim/world/celestial_objects.hpp"

#include <SFML/System/String.hpp>
#include <SFML/Graphics/Rect.hpp>

#include <array>

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace sim { class Simulation; }

namespace app {

sf::String fold(sf::String name);
std::string as_utf8(const sf::String& value);

struct AgentRoster {
    enum class Filter {
        Working,
        All,
        Transit,
        Avoiding,
        Idle,
        Deliveries,
        Stations
    };

    struct Row {
        std::uint32_t id;
        std::string name;
        const char* role;
        std::string location;
        std::string action;
        bool transit;
        bool alert;
    };

    bool open{};
    Filter filter{Filter::Working};
    sf::String query;
    std::vector<Row> rows;
    std::size_t total{};
    std::size_t first{};
    std::size_t cursor{};
    std::size_t capacity{1};
    double refresh_at{};
    sf::FloatRect list;
    sf::FloatRect clear;
    sf::FloatRect close;
    sf::FloatRect scroll;
    std::array<sf::FloatRect, 7> filters{};

    void reset_results();
    void move(int delta);
};

struct StrategyState {
    std::optional<std::uint32_t> inspected_system;
    std::optional<std::uint32_t> inspected_store;
    std::uint64_t amount{1};
    std::array<sf::FloatRect, 6> system_actions{};
    std::array<sf::FloatRect, 2> amount_buttons{};
    sf::FloatRect inspector{};
    sf::FloatRect follow_ship{};
    bool confirming{};
    std::string notice;
    std::optional<std::uint32_t> ship;
    std::optional<std::uint32_t> source;
    std::optional<std::uint32_t> destination;
    std::map<std::uint32_t, std::uint64_t> orders;
    std::map<std::uint32_t, std::uint64_t> cancellations;

    void clear_selection() {
        amount = 1;
        inspected_system.reset();
        inspected_store.reset();
        confirming = false;
        ship.reset();
        source.reset();
        destination.reset();
    }
};

struct NavigationMatch {
    std::uint32_t beacon{};
    std::string label;
    std::optional<std::uint32_t> station;
};

struct NavigationState {
    bool search_open{};
    bool faction_layer{};
    bool links_layer{};
    sf::String query;
    std::optional<std::uint32_t> focus_beacon;
    std::optional<std::uint32_t> focus_station;
    std::optional<sim::Route> previous_route;
    std::string refusal;
    std::vector<sim::Route> routes;
    std::optional<std::uint32_t> destination;
    std::size_t selected{};

    std::vector<NavigationMatch> matches(const sim::Simulation& world, const sim::WorldSystem* system) const;

    bool has_preview() const noexcept { return !routes.empty(); }

    void clear_preview() {
        routes.clear();
        selected = 0;
        destination.reset();
    }
};

} // namespace app
