#pragma once

#include <agents/roster.hpp>

namespace sim {

class Simulation;
class AgentSimulation;

class WorldAgentStore {
    private:
        friend class AgentSimulation;
        static void clear_snapshot(Simulation& world);
        Simulation& simulation;

        explicit WorldAgentStore(Simulation& world) : simulation(world) {}

    public:

        std::optional<agents::AgentRecord> find(std::uint32_t actor) noexcept;
        std::optional<agents::AgentRead> find(std::uint32_t actor) const noexcept;
        bool add(std::uint32_t actor, agents::Role role, std::optional<std::uint32_t> scene);
        void erase(std::uint32_t actor);
};

} // namespace sim
