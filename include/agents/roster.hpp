#pragma once

#include <agents/control.hpp>
#include <agents/decision.hpp>
#include <agents/execution.hpp>
#include <agents/knowledge.hpp>

#include <algorithm>
#include <cstdint>
#include <map>
#include <optional>
#include <unordered_set>
#include <type_traits>
#include <utility>
#include <vector>

namespace agents {

enum class Role {
    Cargo,
    Scout,
    Service,
    Idle
};

// Представление рабочего набора компонентов на время решения.
template <bool ReadOnly>
struct AgentView {
    template <class T>
    using Field = std::conditional_t<ReadOnly, const T, T>;

    std::uint32_t ship;
    Field<Role>& role;
    Field<std::optional<std::uint32_t>>& scene;
    Field<ControlOwnership>& control;
    Field<NavigationKnowledge>& navigation;
    Field<PlanExecution>& plan;
    Field<PlanningRetry>& retry;
    Field<std::optional<std::uint32_t>>& goal;
    Field<std::optional<search::SearchStatus>>& last_plan_status;
    Field<GoalStatus>& goal_status;

    operator AgentView<true>() const noexcept requires (!ReadOnly);
};

using AgentRecord = AgentView<false>;
using AgentRead = AgentView<true>;

// Хранилище для автономного запуска Runtime без приложения.
class LocalAgentStore {
    private:
        struct Data {
            Role role;
            std::optional<std::uint32_t> scene;
            ControlOwnership control;
            NavigationKnowledge navigation;
            PlanExecution plan;
            PlanningRetry retry;
            std::optional<std::uint32_t> goal;
            std::optional<search::SearchStatus> last_plan_status;
            GoalStatus goal_status{GoalStatus::Idle};
        };

        std::map<std::uint32_t, Data> records;

    public:
        std::optional<AgentRecord> find(std::uint32_t actor) noexcept {
            const auto found = records.find(actor);
            if (found == records.end()) return std::nullopt;
            auto& data = found->second;
            return AgentRecord{actor, data.role, data.scene, data.control, data.navigation, data.plan,
                data.retry, data.goal, data.last_plan_status, data.goal_status};
        }

        std::optional<AgentRead> find(std::uint32_t actor) const noexcept {
            const auto found = records.find(actor);
            if (found == records.end()) return std::nullopt;
            const auto& data = found->second;
            return AgentRead{actor, data.role, data.scene, data.control, data.navigation, data.plan,
                data.retry, data.goal, data.last_plan_status, data.goal_status};
        }

        bool add(std::uint32_t actor, Role role, std::optional<std::uint32_t> scene) {
            return records.emplace(actor, Data{role, scene, ControlOwnership{}, {}, {}, {}, {}, {}}).second;
        }

        void erase(std::uint32_t actor) { records.erase(actor); }
};

template <class Store = LocalAgentStore>
class AgentRoster {
    private:
        Store store;
        std::unordered_set<std::uint32_t> actors;
        std::multimap<std::uint32_t, std::uint32_t> by_scene;

        void erase_location(std::uint32_t actor, std::optional<std::uint32_t> scene);

    public:
        explicit AgentRoster(Store storage = {});

        std::optional<AgentRecord> find(std::uint32_t actor) noexcept;
        std::optional<AgentRead> find(std::uint32_t actor) const noexcept;
        bool add(std::uint32_t actor, Role role, std::optional<std::uint32_t> scene);
        bool erase(std::uint32_t actor);
        bool enter_scene(std::uint32_t actor, std::optional<std::uint32_t> scene);
        std::vector<std::uint32_t> in_scene(std::uint32_t scene) const;
        [[nodiscard]] bool indexes_consistent() const;
        std::vector<std::uint32_t> ordered_ships() const;
};

} // namespace agents

#include <agents/roster.tpp>
