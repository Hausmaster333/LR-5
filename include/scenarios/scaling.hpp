#pragma once

#include "scenarios/lr5_roles.hpp"
#include <sim/agents/agent_simulation.hpp>
#include <worldgen/world.hpp>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace sim {

// Данные одного реального мира, а не множество отдельных экземпляров часов.
std::vector<std::uint32_t> populate_scale_world(Simulation& world, AgentSimulation& agents,
                                                       std::uint32_t count, std::uint32_t hot_every = 0);

} // namespace sim
