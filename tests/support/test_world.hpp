#pragma once

#include "sim/simulation.hpp"
#include "support/test_ids.hpp"

#include <stdexcept>
#include <memory>

#include <cstdint>

namespace fixtures {

sim::WorldDefinition transit_world();
sim::WorldDefinition port_world(bool extended = false);
enum class CivilianModelRole {
    Coaster,
    Scout,
    Hauler
};

sim::PrototypeId civilian_design(const sim::Simulation& world, CivilianModelRole role);
sim::ModelPlacement circular_placement(const sim::Simulation& world, sim::PrototypeId model,
    std::uint32_t system, double radius, double phase);
void reset_at_beacon(sim::Simulation& world, std::uint32_t seed, std::uint32_t beacon, bool clear_asteroids = true);

inline sim::Simulation port_simulation(std::uint32_t seed = 42) {
    return sim::Simulation(port_world(), seed);
}

inline sim::Simulation network_simulation(std::uint32_t seed = 42) {
    return sim::Simulation(port_world(true), seed);
}

inline void reset_port_world(sim::Simulation& world, std::uint32_t seed) {
    world.reset(port_world(), seed);
}

inline const sim::WorldSystem& require_home_system(const sim::Simulation& world) {
    const auto* result = world.find_star_system(home_system);
    if (!result) throw std::logic_error("fixture requires its Origin");
    return *result;
}

template <class World>
decltype(auto) require_home_station(World& world) {
    auto* result = world.find_station(home_station);
    if (!result) throw std::logic_error("fixture requires its Origin station");
    return *result;
}

} // namespace fixtures
