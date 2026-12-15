#pragma once

#include "graph/concepts.hpp"
#include "graph/types.hpp"
#include "search/types.hpp"

#include <functional>
#include <optional>
#include <type_traits>
#include <utility>

namespace search {

template <graph::Graph G, class Price = std::identity>
class GraphSearch {
    private:
        using Graph = std::remove_cvref_t<G>;
        using Cursor = decltype(std::declval<const Graph&>().neighbors_at(graph::VertexIndex{}));
        const Graph& source;
        graph::VertexId origin;
        graph::VertexId destination;
        [[no_unique_address]] mutable Price price;

    public:
        using Transition = graph::EdgeId;
        using Cost = std::remove_cvref_t<std::invoke_result_t<Price&, const typename Graph::EdgeDataType&>>;

        class Neighbors {
            private:
                Cursor cursor;
                Price& price;

            public:
                Neighbors(Cursor edges, Price& get_price);
                std::optional<SearchStep<Transition, Cost>> next();
        };

        // Адаптер заимствует граф, а курсор заимствует ещё и функцию цены.
        GraphSearch(const Graph& graph, graph::VertexId from, graph::VertexId to, Price get_price = {});
        GraphSearch(const Graph&& graph, graph::VertexId from, graph::VertexId to, Price get_price = {}) = delete;

        StateIndex start() const;
        bool is_goal(StateIndex index) const;
        Neighbors neighbors(StateIndex index) const &;
        Neighbors neighbors(StateIndex index) const && = delete;
};

template <graph::Graph G, class Price = std::identity>
GraphSearch(const G&, graph::VertexId, graph::VertexId, Price = {}) -> GraphSearch<G, Price>;

} // namespace search

#include "search/graph_search.tpp"
