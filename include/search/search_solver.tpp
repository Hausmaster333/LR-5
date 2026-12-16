#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <type_traits>
#include <utility>

namespace search {

template <class Transition, class Cost>
void SearchSolver<Transition, Cost>::reset() noexcept {
    // Размер массива оставляем по наибольшему индексу за все запросы.
    for (const auto index : touched) {
        records[index].previous = invalid_index;
        records[index].transition.reset();
    }
    touched.clear();
    queue.clear();
}

template <class Transition, class Cost>
auto SearchSolver<Transition, Cost>::record_at(StateIndex index) -> SearchRecord& {
    if (index >= records.size()) records.resize(static_cast<std::size_t>(index) + 1);
    return records[index];
}

template <class Transition, class Cost>
std::vector<Transition> SearchSolver<Transition, Cost>::restore_path(StateIndex start, StateIndex goal) {
    std::vector<Transition> path;
    for (auto index = goal; index != start; index = records[index].previous) {
        path.push_back(std::move(*records[index].transition));
    }
    std::reverse(path.begin(), path.end());
    return path;
}

template <class Transition, class Cost>
template <class Value>
bool SearchSolver<Transition, Cost>::valid_cost(Value value) {
    static_assert(std::is_arithmetic_v<Value>);
    if constexpr (std::floating_point<Value>) {
        if (!std::isfinite(value)) return false;
    }
    return value >= 0;
}

template <class Transition, class Cost>
std::optional<Cost> SearchSolver<Transition, Cost>::add(Cost left, Cost right) {
    constexpr auto maximum = std::numeric_limits<Cost>::max();
    if constexpr (std::floating_point<Cost>) {
        // Вычитаем большее: max() - малая величина может округлиться к max().
        if (std::min(left, right) > maximum - std::max(left, right)) return std::nullopt;
        const Cost sum = left + right;
        if (!std::isfinite(sum)) return std::nullopt;
        return sum;
    } else {
        if (right > maximum - left) return std::nullopt;
        return static_cast<Cost>(left + right);
    }
}

template <class Transition, class Cost>
template <class Value>
std::optional<Cost> SearchSolver<Transition, Cost>::priority_for(Cost cost, Value estimate) {
    if (!valid_cost(estimate)) return std::nullopt;

    // Проверяем до приведения: отрицательная оценка не должна стать беззнаковой.
    constexpr auto maximum = std::numeric_limits<Cost>::max();
    if constexpr (std::integral<Cost> && std::floating_point<Value>) {
        // В отличие от max() граница 2^digits представима точно.
        if (estimate >= std::ldexp(Value{1}, std::numeric_limits<Cost>::digits)) return maximum;
    } else if constexpr (std::integral<Cost> && std::integral<Value>) {
        if constexpr (std::numeric_limits<Value>::digits > std::numeric_limits<Cost>::digits) {
            if (estimate > static_cast<Value>(maximum)) return maximum;
        }
    } else if constexpr (std::floating_point<Value>) {
        if (estimate > maximum) return maximum;
    }
    return add(cost, static_cast<Cost>(estimate)).value_or(maximum);
}

template <class Transition, class Cost>
template <class Problem, class Heuristic>
auto SearchSolver<Transition, Cost>::search(Problem& problem, Heuristic&& heuristic, SearchLimits limits, SearchObserver<Cost> observer) -> Result {
    static_assert(std::same_as<Transition, typename Problem::Transition>);
    static_assert(std::same_as<Cost, typename Problem::Cost>);
    reset();
    SearchMetrics metrics;
    bool overflow_detected = false;

    const auto fail = [&](SearchStatus status) {
        observer({SearchEventKind::Finished, invalid_index, invalid_index, {}, {}, status});
        return Result{status, {}, Cost{}, metrics};
    };
    const auto enqueue = [&](Entry entry) {
        queue.push(entry);
        observer({SearchEventKind::QueuePush, entry.index, invalid_index, entry.cost, entry.priority, {}});
        ++metrics.queue_pushes;
        metrics.peak_queue_size = std::max(metrics.peak_queue_size, queue.size());
        metrics.discovered = touched.size();
    };

    const auto start = problem.start();
    if (start == invalid_index) return fail(SearchStatus::InvalidQuery);
    const auto initial_priority = priority_for(Cost{}, std::invoke(heuristic, StateIndex{start}));
    if (!initial_priority) return fail(SearchStatus::InvalidCost);

    record_at(start).cost = Cost{};
    touched.push_back(start);
    records[start].previous = start;
    observer({SearchEventKind::Discovered, start, invalid_index, {}, *initial_priority, {}});
    enqueue({*initial_priority, Cost{}, start});

    while (!queue.empty()) {
        // Копия переживёт рост records и хранилища задачи внутри next().
        const auto current = queue.pop();
        ++metrics.queue_pops;
        observer({SearchEventKind::QueuePop, current.index, invalid_index, current.cost, current.priority, {}});
        if (current.cost > records[current.index].cost) continue;
        if (problem.is_goal(current.index)) {
            auto path = restore_path(start, current.index);
            observer({SearchEventKind::PathFound, current.index, invalid_index, current.cost, current.priority, {}});
            observer({SearchEventKind::Finished, current.index, invalid_index, current.cost, current.priority, SearchStatus::Found});
            return Result{SearchStatus::Found, std::move(path), current.cost, metrics};
        }
        if (metrics.expanded == limits.max_expansions) return fail(SearchStatus::BudgetExceeded);
        ++metrics.expanded;
        observer({SearchEventKind::Expanded, current.index, invalid_index, current.cost, current.priority, {}});
        auto&& neighbors = problem.neighbors(current.index);
        while (auto step = neighbors.next()) {
            ++metrics.transitions_checked;
            if (step->to == invalid_index) return fail(SearchStatus::InvalidQuery);
            if (!valid_cost(step->cost)) return fail(SearchStatus::InvalidCost);
            const auto candidate = add(current.cost, step->cost);
            if (!candidate) {
                overflow_detected = true;
                continue;
            }

            auto& record = record_at(step->to);
            if (record.previous != invalid_index && *candidate >= record.cost) continue;
            const auto priority = priority_for(*candidate, std::invoke(heuristic, StateIndex{step->to}));
            if (!priority) return fail(SearchStatus::InvalidCost);

            // Записываем индекс до публикации previous, в том числе при исключениях.
            const auto discovered = record.previous == invalid_index;
            if (discovered) touched.push_back(step->to);
            std::optional<std::uint64_t> trace_id;
            if (observer.notify) {
                if constexpr (std::unsigned_integral<Transition>) trace_id = step->transition;
                else if constexpr (requires (const Transition& value) {
                    { value.value } -> std::convertible_to<std::uint64_t>;
                }) trace_id = static_cast<std::uint64_t>(step->transition.value);
            }
            record.transition.emplace(std::move(step->transition));
            record.cost = *candidate;
            record.previous = current.index;
            if (discovered)
                observer({SearchEventKind::Discovered, step->to, current.index, *candidate, *priority, {}, trace_id});
            observer({SearchEventKind::Relaxed, step->to, current.index, *candidate, *priority, {}, trace_id});
            ++metrics.relaxations;
            enqueue({*priority, *candidate, step->to});
        }
    }
    return fail(overflow_detected ? SearchStatus::CostLimitReached : SearchStatus::NoPath);
}

template <class Transition, class Cost>
template <SearchProblem Problem>
auto SearchSolver<Transition, Cost>::dijkstra(Problem&& problem, SearchLimits limits, SearchObserver<Cost> observer) -> Result {
    return search(problem, [](StateIndex) { return Cost{}; }, limits, observer);
}

template <class Transition, class Cost>
template <SearchProblem Problem>
requires requires (Problem& task, StateIndex index) { task.heuristic(index); }
auto SearchSolver<Transition, Cost>::a_star(Problem&& problem, SearchLimits limits, SearchObserver<Cost> observer) -> Result {
    return search(problem, [&](StateIndex index) { return problem.heuristic(index); }, limits, observer);
}

template <class Transition, class Cost>
template <SearchProblem Problem, class Heuristic>
requires std::invocable<Heuristic&, StateIndex>
auto SearchSolver<Transition, Cost>::a_star(Problem&& problem, Heuristic&& heuristic, SearchLimits limits, SearchObserver<Cost> observer) -> Result {
    return search(problem, heuristic, limits, observer);
}

} // namespace search
