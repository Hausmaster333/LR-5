#pragma once

#include "sim/simulation.hpp"
#include "scenarios/lr5_roles.hpp"

#include <stdexcept>
#include <memory>

#include <cstdint>

namespace scenarios {

sim::WorldDefinition make_lr5();
std::unique_ptr<sim::AgentSimulation> make_lr5_civilian_controller(sim::Simulation& world);
enum class CivilianModelRole {
    Coaster,
    Scout,
    Hauler
};

sim::PrototypeId civilian_design(const sim::Simulation& world, CivilianModelRole role);
sim::ModelPlacement circular_placement(const sim::Simulation& world, sim::PrototypeId model,
    std::uint32_t system, double radius, double phase);
void reset_lr5_strategy_demo(sim::Simulation& world, std::uint32_t seed);
void reset_lr5_at_beacon(sim::Simulation& world, std::uint32_t seed, std::uint32_t beacon, bool clear_asteroids = true);
void reset_lr5_civilian_session(sim::Simulation& world, std::uint32_t seed);

inline sim::Simulation make_lr5_simulation(std::uint32_t seed = 42) {
    return sim::Simulation(make_lr5(), seed);
}

inline void reset_lr5(sim::Simulation& world, std::uint32_t seed) {
    world.reset(make_lr5(), seed);
}

inline const sim::WorldSystem& require_lr5_solar_system(const sim::Simulation& world) {
    const auto* result = world.find_star_system(lr5_solar_system);
    if (!result) throw std::logic_error("LR-5 requires its Solar System");
    return *result;
}

template <class World>
decltype(auto) require_lr5_solar_station(World& world) {
    auto* result = world.find_station(lr5_solar_station);
    if (!result) throw std::logic_error("LR-5 requires its Solar station");
    return *result;
}

} // namespace scenarios
