#pragma once

#include <agents/observations.hpp>
#include <agents/roster.hpp>

#include <algorithm>
#include <map>
#include <optional>
#include <stdexcept>
#include <span>
#include <utility>
#include <vector>

namespace agents {

struct PlanningInput {
    std::uint64_t revision;
    NeedLevel minimum_level;
    std::vector<GoalCandidate> goals;
};

struct PlannerOutcome {
    search::SearchStatus status;
    std::vector<PlannedAction> path;
    std::size_t expanded{};
};

struct AgentCommand {
    std::uint32_t ship;
    ControlPermit permit;
    IssuedAction issued;
};

struct RuntimeLimits {
    std::size_t per_tick{256};
    std::size_t initial_attempt{32};
    std::size_t maximum_attempt{128};
    std::size_t critical_limit{128};
    std::uint64_t starvation_age{100};
};

// Порт домена: наблюдение и планирование читают снимок, исполнение меняет мир
// только после того, как решения всех агентов собраны.
class AgentDomain {
    public:
        virtual ~AgentDomain() = default;
        virtual void apply_events(std::uint64_t tick) = 0;
        virtual bool decision_due(const AgentRead&, std::uint64_t) { return true; }
        virtual std::optional<OwnState> observe(AgentRecord& agent, std::uint64_t tick) = 0;
        virtual PlanningInput evaluate(const AgentRead& agent, const OwnState& observed) const = 0;
        virtual PlannerOutcome plan(const AgentRead& agent, const OwnState& observed,
                                    std::uint32_t goal, std::size_t expansion_limit) const = 0;
        virtual void continue_accepted(std::size_t&) {}
        virtual std::optional<ActionOutcome> execute(const AgentCommand& command) = 0;
};

template <class Store = LocalAgentStore>
class AgentRuntime {
    private:
        struct Work {
            std::uint32_t ship;
            OwnState observed;
            PlanningInput inputs;
        };

        AgentRoster<Store> roster;
        RuntimeLimits limits;
        std::map<std::uint32_t, std::uint64_t> queued_since;
        std::optional<std::uint64_t> previous_tick;

        std::size_t prospective_budget(const PlanningRetry& retry, std::uint64_t revision) const;

    public:
        explicit AgentRuntime(RuntimeLimits settings = {}, Store storage = {});

        AgentRoster<Store>& agents() noexcept;
        const AgentRoster<Store>& agents() const noexcept;

        bool confirm(std::uint32_t ship, std::uint64_t token, ActionOutcome outcome);
        void tick(std::uint64_t now, AgentDomain& domain,
                  std::optional<std::span<const std::uint32_t>> selected = std::nullopt);
};

} // namespace agents

#include <agents/runtime.tpp>
