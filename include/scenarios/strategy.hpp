#pragma once

#include "scenarios/lr5_roles.hpp"
#include <sim/agents/agent_simulation.hpp>
#include <worldgen/world.hpp>

#include <cmath>
#include <stdexcept>

namespace sim {

struct StrategyScenario {
    std::uint32_t ship;
    std::uint32_t scout;
    std::uint32_t source;
    std::uint32_t transfer;
    std::uint32_t target;
    graph::EdgeId shortcut;
};

StrategyScenario create_strategy_scenario(Simulation& world, AgentSimulation& agents);

} // namespace sim
