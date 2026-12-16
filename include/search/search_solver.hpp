#pragma once

#include "containers/binary_heap.hpp"
#include "search/concepts.hpp"
#include "search/types.hpp"

#include <compare>
#include <concepts>
#include <optional>
#include <vector>

namespace search {

template <class Transition, class Cost>
class SearchSolver {
    private:
        using Result = SearchResult<Transition, Cost>;

        struct SearchRecord {
            Cost cost{};
            StateIndex previous = invalid_index;
            // У старта нет перехода; действие может не иметь конструктора по умолчанию.
            std::optional<Transition> transition;
        };

        struct Entry {
            Cost priority;
            Cost cost;
            StateIndex index;

            auto operator<=>(const Entry&) const = default;
        };

        std::vector<SearchRecord> records;
        std::vector<StateIndex> touched;
        containers::BinaryMinHeap<Entry> queue;

        void reset() noexcept;
        SearchRecord& record_at(StateIndex index);
        std::vector<Transition> restore_path(StateIndex start, StateIndex goal);

        template <class Value>
        static bool valid_cost(Value value);
        static std::optional<Cost> add(Cost left, Cost right);
        template <class Value>
        static std::optional<Cost> priority_for(Cost cost, Value estimate);

        template <class Problem, class Heuristic>
        Result search(Problem& problem, Heuristic&& heuristic, SearchLimits limits, SearchObserver<Cost> observer);

    public:
        template <SearchProblem Problem>
        Result dijkstra(Problem&& problem, SearchLimits limits = {}, SearchObserver<Cost> observer = {});

        template <SearchProblem Problem>
        requires requires (Problem& task, StateIndex index) { task.heuristic(index); }
        Result a_star(Problem&& problem, SearchLimits limits = {}, SearchObserver<Cost> observer = {});

        template <SearchProblem Problem, class Heuristic>
        requires std::invocable<Heuristic&, StateIndex>
        Result a_star(Problem&& problem, Heuristic&& heuristic, SearchLimits limits = {}, SearchObserver<Cost> observer = {});
};

} // namespace search

#include "search/search_solver.tpp"
