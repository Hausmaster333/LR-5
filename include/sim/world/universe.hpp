#pragma once

#include "sim/world/star_system.hpp"
#include "sim/navigation/route_graph.hpp"
#include <vector>
#include <string>
#include <cstdint>

namespace sim {

struct NavigationNetwork {
    RouteGraph route_graph;
};

struct Galaxy {
    std::uint32_t id{0};
    std::string name;
    Vec2 universe_position_ly;
    std::vector<StarSystem> star_systems;
};

struct Universe {
    std::vector<Galaxy> galaxies;
    NavigationNetwork navigation_network;
};

} // namespace sim
