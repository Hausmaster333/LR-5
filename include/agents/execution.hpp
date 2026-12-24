#pragma once

#include <agents/goap.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace agents {

enum class ActionOutcome {
    Succeeded,
    Rejected,
    Cancelled
};

enum class PlanProgress {
    Idle,
    Ready,
    AwaitingResult,
    Succeeded,
    Replan
};

struct IssuedAction {
    std::uint64_t token;
    PlannedAction action;
};

class PlanExecution {
    private:
        std::vector<PlannedAction> path;
        std::size_t next_index{};
        std::uint64_t counter{};
        std::optional<std::uint64_t> in_flight;
        PlanProgress state{PlanProgress::Idle};
        bool replan_at_boundary{};

    public:
        [[nodiscard]] std::optional<std::uint64_t> awaiting_token() const noexcept {
            return in_flight;
        }

        PlanProgress progress() const noexcept {
            return state;
        }

        // Не копируем маршруты при отображении плана выбранного агента.
        std::optional<ActionKind> remaining_action(std::size_t offset) const noexcept {
            if ((state != PlanProgress::Ready && state != PlanProgress::AwaitingResult) ||
                (replan_at_boundary && offset) || offset >= path.size() - next_index) return {};
            return path[next_index + offset].kind;
        }

        bool replan_requested() const noexcept {
            return replan_at_boundary;
        }

        bool replace(std::vector<PlannedAction> next) noexcept {
            if (in_flight) {
                return false;
            }
            path = std::move(next);
            next_index = 0;
            replan_at_boundary = false;
            state = path.empty() ? PlanProgress::Succeeded : PlanProgress::Ready;
            return true;
        }

        void reset() noexcept {
            // Отчёт старой миссии никогда не совпадает с токеном новой.
            path.clear();
            next_index = 0;
            in_flight.reset();
            state = PlanProgress::Idle;
            replan_at_boundary = false;
        }

        void request_replan() noexcept {
            if (in_flight) {
                replan_at_boundary = true;
            } else {
                state = PlanProgress::Replan;
            }
        }

        std::optional<IssuedAction> issue() {
            if (state != PlanProgress::Ready || counter == std::numeric_limits<std::uint64_t>::max()) {
                return std::nullopt;
            }
            IssuedAction issued{counter + 1U, path[next_index]};
            in_flight = ++counter;
            state = PlanProgress::AwaitingResult;
            return issued;
        }

        bool confirm(std::uint64_t token, ActionOutcome outcome) noexcept {
            if (in_flight != token) {
                return false;
            }
            in_flight.reset();
            if (outcome != ActionOutcome::Succeeded || replan_at_boundary) {
                state = PlanProgress::Replan;
                return true;
            }
            ++next_index;
            state = next_index == path.size() ? PlanProgress::Succeeded : PlanProgress::Ready;
            return true;
        }
};

}
