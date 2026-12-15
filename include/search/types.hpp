#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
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

enum class SearchStatus {
    Found,
    NoPath,
    CostLimitReached,
    BudgetExceeded,
    InvalidQuery,
    InvalidCost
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
