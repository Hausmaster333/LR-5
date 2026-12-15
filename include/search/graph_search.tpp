#pragma once

#include <stdexcept>
#include <utility>

namespace search {

template <graph::Graph G, class Price>
GraphSearch<G, Price>::GraphSearch(const Graph& graph, graph::VertexId from, graph::VertexId to, Price get_price)
    : source(graph), origin(from), destination(to), price(std::move(get_price)) {}

template <graph::Graph G, class Price>
StateIndex GraphSearch<G, Price>::start() const {
    // Между запросами вершины могли переместиться или исчезнуть.
    if constexpr (requires { source.contains_vertex(origin); }) {
        if (!source.contains_vertex(origin) || !source.contains_vertex(destination)) return invalid_index;
        return source.index_of(origin);
    } else {
        // Минимальный концепт Graph гарантирует только проверяемый index_of.
        try {
            if (source.index_of(destination) == invalid_index) return invalid_index;
            return source.index_of(origin);
        } catch (const std::out_of_range&) {
            return invalid_index;
        }
    }
}

template <graph::Graph G, class Price>
bool GraphSearch<G, Price>::is_goal(StateIndex index) const {
    return source.id_at(index) == destination;
}

template <graph::Graph G, class Price>
auto GraphSearch<G, Price>::neighbors(StateIndex index) const & -> Neighbors {
    return Neighbors(source.neighbors_at(index), price);
}

template <graph::Graph G, class Price>
GraphSearch<G, Price>::Neighbors::Neighbors(Cursor edges, Price& get_price)
    : cursor(std::move(edges)), price(get_price) {}

template <graph::Graph G, class Price>
auto GraphSearch<G, Price>::Neighbors::next() -> std::optional<SearchStep<Transition, Cost>> {
    const auto edge = cursor.next();
    if (!edge) return std::nullopt;
    return SearchStep<Transition, Cost>{edge->to, edge->id, std::invoke(price, edge->data)};
}

} // namespace search
