#pragma once

#include <search/search_solver.hpp>
#include <worldgen/free_warp.hpp>

#include <compare>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace agents {

enum class ActionKind {
    Travel,
    Dock,
    Refuel,
    Repair,
    Undock,
    Load,
    Deliver,
    Survey,
    Approach,
    Arrive,
    RequestSupply,
    CommissionMining,
    OfferCargo
};

struct NavigationStep {
    std::uint32_t from;
    std::uint32_t to;
    std::optional<graph::EdgeId> edge;
    std::optional<worldgen::FreeWarpLeg> free;
    travel::Quote quote;
};

struct PlannedAction {
    ActionKind kind;
    std::uint32_t target;
    std::uint32_t variant;
    std::vector<NavigationStep> route{};
};

struct PlanningState {
    std::uint32_t location{};
    std::uint32_t task{};
    std::uint64_t facts{};
    // Целочисленные единицы игровой модели; ресурсы не склеиваются в одну цену.
    std::uint64_t fuel{};
    std::uint64_t energy{};
    std::uint32_t service_station{};

    auto operator<=>(const PlanningState&) const = default;
};

struct PlanningTransition {
    PlanningState result;
    PlannedAction action;
    std::uint64_t cost;
};

struct PlanningGoal {
    std::uint64_t required{};
    std::uint64_t forbidden{};

    bool matches(const PlanningState& state) const noexcept {
        return (state.facts & required) == required && (state.facts & forbidden) == 0;
    }
};

class GoapProblem {
    public:
        using Transition = PlannedAction;
        using Cost = std::uint64_t;
        using Enumerate = std::function<std::vector<PlanningTransition>(PlanningState)>;

    private:
        using Step = search::SearchStep<Transition, Cost>;

        PlanningGoal goal;
        Enumerate enumerate;
        std::vector<PlanningState> states;
        std::map<PlanningState, search::StateIndex> indices;

        search::StateIndex intern(const PlanningState& state) {
            if (const auto found = indices.find(state); found != indices.end()) {
                return found->second;
            }
            if (states.size() >= search::invalid_index) {
                throw std::length_error("GOAP state index exhausted");
            }
            const auto index = static_cast<search::StateIndex>(states.size());
            states.push_back(state);
            try {
                indices.emplace(state, index);
            } catch (...) {
                states.pop_back();
                throw;
            }
            return index;
        }

        class Cursor {
            private:
                GoapProblem* owner;
                std::vector<PlanningTransition> transitions;
                std::size_t next_index{};

            public:
                Cursor(GoapProblem& problem, std::vector<PlanningTransition> candidates)
                    : owner(&problem), transitions(std::move(candidates)) {}

                std::optional<Step> next() {
                    if (next_index == transitions.size()) {
                        return std::nullopt;
                    }
                    const auto& candidate = transitions[next_index];
                    const auto index = owner->intern(candidate.result);
                    ++next_index;
                    return Step{index, candidate.action, candidate.cost};
                }
        };

    public:
        GoapProblem(PlanningState initial, PlanningGoal objective, Enumerate candidates)
            : goal(objective), enumerate(std::move(candidates)) {
            if (!enumerate || (goal.required & goal.forbidden) != 0) {
                throw std::invalid_argument("invalid GOAP goal or transition provider");
            }
            intern(initial);
        }

        search::StateIndex start() const noexcept {
            return 0;
        }

        bool is_goal(search::StateIndex index) const {
            return goal.matches(states.at(index));
        }

        Cursor neighbors(search::StateIndex index) & {
            return Cursor(*this, enumerate(states.at(index)));
        }

        Cursor neighbors(search::StateIndex) && = delete;
};

}
