#pragma once


#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <tuple>
#include <vector>

namespace agents {

enum class NeedLevel {
    Normal,
    Service,
    Critical
};

struct GoalCandidate {
    std::uint32_t id;
    NeedLevel level;
    std::int32_t utility;
    bool feasible;
};

enum class GoalStatus {
    Selected,
    SafeWait,
    Idle
};

struct GoalChoice {
    GoalStatus status;
    std::optional<std::uint32_t> id;
};

inline GoalChoice choose_goal(const std::vector<GoalCandidate>& goals, NeedLevel minimum_level,
                              std::optional<std::uint32_t> current, std::uint32_t switch_margin) {
    const GoalCandidate* best = nullptr;
    const GoalCandidate* held = nullptr;
    for (const auto& candidate : goals) {
        if (!candidate.feasible || candidate.level < minimum_level) {
            continue;
        }
        if (candidate.id == current) {
            held = &candidate;
        }
        if (!best || candidate.level > best->level ||
            (candidate.level == best->level && (candidate.utility > best->utility ||
             (candidate.utility == best->utility && candidate.id < best->id)))) {
            best = &candidate;
        }
    }
    if (!best) {
        return {minimum_level == NeedLevel::Normal ? GoalStatus::Idle : GoalStatus::SafeWait,
                std::nullopt};
    }
    if (held && best->level == held->level &&
        static_cast<std::int64_t>(best->utility) - held->utility <= switch_margin) {
        best = held;
    }
    return {GoalStatus::Selected, best->id};
}

struct PlanningRetry {
    std::uint64_t revision{};
    std::size_t attempted{};
    bool needs_plan{true};

    bool eligible(std::uint64_t current_revision, std::size_t next_budget) const noexcept {
        return needs_plan || current_revision != revision || next_budget > attempted;
    }

    void exhausted(std::uint64_t current_revision, std::size_t used_budget) noexcept {
        revision = current_revision;
        attempted = used_budget;
        needs_plan = false;
    }
};

struct PlanningRequest {
    std::uint32_t ship;
    NeedLevel priority;
    std::uint64_t ready_since;
};

inline std::vector<PlanningRequest> order_requests(std::vector<PlanningRequest> requests,
                                                   std::uint64_t now, std::uint64_t starvation_age) {
    const auto key = [&](const PlanningRequest& request) {
        const auto age = now >= request.ready_since ? now - request.ready_since : 0U;
        const auto lane = request.priority == NeedLevel::Critical ? 0U : age >= starvation_age ? 1U
            : request.priority == NeedLevel::Service ? 2U : 3U;
        return std::tuple{lane, request.ready_since, request.ship};
    };
    std::sort(requests.begin(), requests.end(), [&](const auto& left, const auto& right) {
        return key(left) < key(right);
    });
    return requests;
}

}
