#include "sim/agents/world_agent_store.hpp"
#include "sim/simulation.hpp"

namespace sim {

struct AgentProfile {
    using StableStorage = void;
    using SnapshotStorage = void;

    agents::Role role;
    std::optional<std::uint32_t> scene;
};

struct AgentControl {
    using StableStorage = void;
    using SnapshotStorage = void;

    agents::ControlOwnership controller;
};

struct AgentNavigation {
    using StableStorage = void;
    using SnapshotStorage = void;

    agents::NavigationKnowledge knowledge;
};

struct AgentProgress {
    using StableStorage = void;
    using SnapshotStorage = void;

    agents::PlanExecution plan;
    agents::PlanningRetry retry;
};

struct AgentGoal {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::optional<std::uint32_t> goal;
    std::optional<search::SearchStatus> last_plan_status;
    agents::GoalStatus goal_status{agents::GoalStatus::Idle};
};

std::optional<agents::AgentRecord> WorldAgentStore::find(std::uint32_t actor) noexcept {
    auto& world = simulation.world_entities();
    const auto entity = world.resolve(actor);
    auto* profile = world.try_get<AgentProfile>(entity);
    if (!profile) return std::nullopt;
    auto& progress = world.get<AgentProgress>(entity);
    auto& goal = world.get<AgentGoal>(entity);
    return agents::AgentRecord{actor, profile->role, profile->scene, world.get<AgentControl>(entity).controller,
        world.get<AgentNavigation>(entity).knowledge, progress.plan, progress.retry, goal.goal,
        goal.last_plan_status, goal.goal_status};
}

std::optional<agents::AgentRead> WorldAgentStore::find(std::uint32_t actor) const noexcept {
    const auto& world = std::as_const(simulation).world_entities();
    const auto entity = world.resolve(actor);
    auto* profile = world.try_get<AgentProfile>(entity);
    if (!profile) return std::nullopt;
    auto& progress = world.get<AgentProgress>(entity);
    auto& goal = world.get<AgentGoal>(entity);
    return agents::AgentRead{actor, profile->role, profile->scene, world.get<AgentControl>(entity).controller,
        world.get<AgentNavigation>(entity).knowledge, progress.plan, progress.retry, goal.goal,
        goal.last_plan_status, goal.goal_status};
}

bool WorldAgentStore::add(std::uint32_t actor, agents::Role role, std::optional<std::uint32_t> scene) {
    auto& world = simulation.world_entities();
    const auto entity = world.resolve(actor);
    if (entity == ecs::null_entity || world.try_get<AgentProfile>(entity)) return false;
    try {
        world.emplace<AgentProgress>(entity);
        world.emplace<AgentGoal>(entity);
        world.emplace<AgentControl>(entity);
        world.emplace<AgentNavigation>(entity);
        world.emplace<AgentProfile>(entity, AgentProfile{role, scene});
    } catch (...) {
        erase(actor);
        throw;
    }
    return true;
}

void WorldAgentStore::clear_snapshot(Simulation& simulation) {
    auto& world = simulation.world_entities();
    world.remove_all<AgentProfile>();
    world.remove_all<AgentControl>();
    world.remove_all<AgentNavigation>();
    world.remove_all<AgentGoal>();
    world.remove_all<AgentProgress>();
}

void WorldAgentStore::erase(std::uint32_t actor) {
    auto& world = simulation.world_entities();
    const auto entity = world.resolve(actor);
    world.remove<AgentProfile>(entity);
    world.remove<AgentControl>(entity);
    world.remove<AgentNavigation>(entity);
    world.remove<AgentGoal>(entity);
    world.remove<AgentProgress>(entity);
}

} // namespace sim
