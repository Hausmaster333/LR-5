#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace search {

using StateIndex = std::uint32_t;
inline constexpr auto invalid_index = std::numeric_limits<StateIndex>::max();

template <class Transition, class Cost>
struct SearchStep {
    StateIndex to;
    Transition transition;
    Cost cost;
};

enum class YenStatus {
    Complete,
    Exhausted,
    CostLimitReached,
    BudgetExceeded,
    InvalidQuery,
    InvalidCost
};

enum class SearchStatus {
    Found,
    NoPath,
    CostLimitReached,
    BudgetExceeded,
    InvalidQuery,
    InvalidCost
};

enum class SearchEventKind {
    Discovered,
    Expanded,
    Relaxed,
    QueuePush,
    QueuePop,
    PathFound,
    Finished
};

template <class Cost>
struct SearchEvent {
    SearchEventKind kind;
    StateIndex state = invalid_index;
    StateIndex previous = invalid_index;
    Cost cost{};
    Cost priority{};
    std::optional<SearchStatus> status;
    std::optional<std::uint64_t> transition_id{};
};

template <class Cost>
struct SearchObserver {
    void* context{};
    void (*notify)(void*, const SearchEvent<Cost>&){};

    void operator()(const SearchEvent<Cost>& event) const {
        if (notify) notify(context, event);
    }
};

struct SearchMetrics {
    std::size_t expanded{};
    std::size_t discovered{};
    std::size_t transitions_checked{};
    std::size_t relaxations{};
    std::size_t queue_pushes{};
    std::size_t queue_pops{};
    std::size_t peak_queue_size{};
};

template <class Transition, class Cost>
struct SearchResult {
    SearchStatus status;
    std::vector<Transition> path;
    Cost cost{};
    SearchMetrics metrics{};

    bool is_found() const noexcept;
};

struct SearchLimits {
    std::size_t max_expansions = std::numeric_limits<std::size_t>::max();
};

} // namespace search

#include "search/types.tpp"
