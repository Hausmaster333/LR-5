#pragma once

#include "search/types.hpp"

#include <concepts>
#include <optional>
#include <type_traits>
#include <utility>

namespace search {

// Неявная задача может создавать новые состояния во время обхода.
template <class P>
concept SearchProblem = requires (P& problem, StateIndex index) {
    typename std::remove_cvref_t<P>::Transition;
    typename std::remove_cvref_t<P>::Cost;
    requires std::is_arithmetic_v<typename std::remove_cvref_t<P>::Cost>
        && (!std::same_as<typename std::remove_cvref_t<P>::Cost, bool>);
    { problem.start() } -> std::same_as<StateIndex>;
    { problem.is_goal(index) } -> std::convertible_to<bool>;
    { std::declval<decltype(problem.neighbors(index))&>().next() } ->
        std::same_as<std::optional<SearchStep<typename std::remove_cvref_t<P>::Transition,
            typename std::remove_cvref_t<P>::Cost>>>;
};

} // namespace search
