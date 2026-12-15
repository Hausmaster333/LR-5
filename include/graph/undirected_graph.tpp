#pragma once

#include <limits>
#include <stdexcept>
#include <utility>

namespace graph {

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
UndirectedGraph<EdgeData, VertexData>::Vertex::Vertex(VertexData&& new_data)
    : data(std::move_if_noexcept(new_data)) {}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
VertexId UndirectedGraph<EdgeData, VertexData>::add_vertex(VertexData data) {
    return vertex_storage.emplace(std::move(data));
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
void UndirectedGraph<EdgeData, VertexData>::remove_vertex(VertexId id) {
    auto& arcs = vertex_storage.get(id).arcs;
    while (!arcs.empty()) {
        remove_edge(edge_storage.id_at(arcs.back().edge));
    }

    if (const auto moved = vertex_storage.remove(id)) {
        for (const auto& arc : vertex_storage.at(moved->to).arcs) {
            auto& record = edge_storage.at(arc.edge);
            if (record.from.vertex == moved->from) {
                record.from.vertex = moved->to;
            }
            if (record.to.vertex == moved->from) {
                record.to.vertex = moved->to;
            }
            vertex_storage.at(record.from.vertex).arcs[record.from.position].to = record.to.vertex;
            vertex_storage.at(record.to.vertex).arcs[record.to.position].to = record.from.vertex;
        }
    }
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
VertexData& UndirectedGraph<EdgeData, VertexData>::vertex(VertexId id) {
    return vertex_storage.get(id).data;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
const VertexData& UndirectedGraph<EdgeData, VertexData>::vertex(VertexId id) const {
    return vertex_storage.get(id).data;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
bool UndirectedGraph<EdgeData, VertexData>::contains_vertex(VertexId id) const noexcept {
    return vertex_storage.contains(id);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::size_t UndirectedGraph<EdgeData, VertexData>::vertex_count() const noexcept {
    return vertex_storage.size();
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
EdgeId UndirectedGraph<EdgeData, VertexData>::add_edge(VertexId from, VertexId to, EdgeData data) {
    const auto from_index = vertex_storage.index_of(from);
    const auto to_index = vertex_storage.index_of(to);
    auto& source = vertex_storage.at(from_index);
    auto& target = vertex_storage.at(to_index);
    const auto from_size = source.arcs.size();
    const auto to_size = target.arcs.size();
    if (edge_storage.size() >= std::numeric_limits<EdgeIndex>::max()
        || from_size > std::numeric_limits<std::uint32_t>::max()
        || to_size > std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("UndirectedGraph: edge index or position limit");
    }

    const auto edge_index = static_cast<EdgeIndex>(edge_storage.size());
    const Endpoint first{from_index, static_cast<std::uint32_t>(from_size)};
    const Endpoint second{to_index, static_cast<std::uint32_t>(to_size)};
    const bool loop = from_index == to_index;
    source.arcs.push_back({to_index, edge_index});
    try {
        if (!loop) {
            target.arcs.push_back({from_index, edge_index});
        }
        const auto id = edge_storage.emplace(first, second, std::move_if_noexcept(data));
        if (loop) {
            ++source.loops;
        }
        return id;
    } catch (...) {
        source.arcs.pop_back();
        if (!loop && target.arcs.size() != to_size) {
            target.arcs.pop_back();
        }
        throw;
    }
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
void UndirectedGraph<EdgeData, VertexData>::erase_arc(Endpoint endpoint) {
    auto& arcs = vertex_storage.at(endpoint.vertex).arcs;
    if (endpoint.position != arcs.size() - 1) {
        const auto arc = arcs.back();
        arcs[endpoint.position] = arc;
        auto& record = edge_storage.at(arc.edge);
        // У перемещённой петли обе позиции адресуют одну запись смежности.
        if (record.from.vertex == endpoint.vertex) {
            record.from.position = endpoint.position;
        }
        if (record.to.vertex == endpoint.vertex) {
            record.to.position = endpoint.position;
        }
    }
    arcs.pop_back();
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
void UndirectedGraph<EdgeData, VertexData>::remove_edge(EdgeId id) {
    const auto& record = edge_storage.get(id);
    erase_arc(record.from);
    if (record.from.vertex == record.to.vertex) {
        --vertex_storage.at(record.from.vertex).loops;
    } else {
        erase_arc(record.to);
    }

    if (const auto moved = edge_storage.remove(id)) {
        const auto& relocated = edge_storage.at(moved->to);
        vertex_storage.at(relocated.from.vertex).arcs[relocated.from.position].edge = moved->to;
        vertex_storage.at(relocated.to.vertex).arcs[relocated.to.position].edge = moved->to;
    }
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
EdgeData& UndirectedGraph<EdgeData, VertexData>::edge(EdgeId id) {
    return edge_storage.get(id).data;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
const EdgeData& UndirectedGraph<EdgeData, VertexData>::edge(EdgeId id) const {
    return edge_storage.get(id).data;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
bool UndirectedGraph<EdgeData, VertexData>::contains_edge(EdgeId id) const noexcept {
    return edge_storage.contains(id);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::size_t UndirectedGraph<EdgeData, VertexData>::edge_count() const noexcept {
    return edge_storage.size();
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
Endpoints UndirectedGraph<EdgeData, VertexData>::endpoints(EdgeId id) const {
    const auto& record = edge_storage.get(id);
    return {id_at(record.from.vertex), id_at(record.to.vertex)};
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
auto UndirectedGraph<EdgeData, VertexData>::vertices() const noexcept -> Vertices {
    return Vertices(*this);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
auto UndirectedGraph<EdgeData, VertexData>::edges() const noexcept -> Edges {
    return Edges(*this);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
auto UndirectedGraph<EdgeData, VertexData>::neighbors(VertexId id) const -> Neighbors {
    return Neighbors(*this, neighbors_at(index_of(id)));
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
auto UndirectedGraph<EdgeData, VertexData>::neighbors_at(VertexIndex index) const -> IndexedNeighbors {
    return IndexedNeighbors(*this, vertex_storage.at(index));
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
VertexIndex UndirectedGraph<EdgeData, VertexData>::index_of(VertexId id) const {
    return vertex_storage.index_of(id);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
VertexId UndirectedGraph<EdgeData, VertexData>::id_at(VertexIndex index) const {
    return vertex_storage.id_at(index);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::size_t UndirectedGraph<EdgeData, VertexData>::degree(VertexId id) const {
    const auto& record = vertex_storage.get(id);
    return record.arcs.size() + record.loops;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
void UndirectedGraph<EdgeData, VertexData>::clear() noexcept {
    edge_storage.clear();
    vertex_storage.clear();
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
UndirectedGraph<EdgeData, VertexData>::Edges::Edges(const UndirectedGraph& source) noexcept : graph(source) {}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::optional<EdgeView<EdgeData>> UndirectedGraph<EdgeData, VertexData>::Edges::next() {
    if (position == graph.edge_count()) {
        return std::nullopt;
    }
    const auto index = static_cast<EdgeIndex>(position++);
    const auto& record = graph.edge_storage.at(index);
    return EdgeView<EdgeData>{graph.edge_storage.id_at(index), graph.id_at(record.from.vertex),
        graph.id_at(record.to.vertex), record.data};
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
UndirectedGraph<EdgeData, VertexData>::IndexedNeighbors::IndexedNeighbors(
    const UndirectedGraph& source, const Vertex& vertex) noexcept : graph(source), arcs(vertex.arcs) {}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::optional<Neighbor<EdgeData, VertexIndex>> UndirectedGraph<EdgeData, VertexData>::IndexedNeighbors::next() {
    if (position == arcs.size()) {
        return std::nullopt;
    }
    const auto& arc = arcs[position++];
    const auto& record = graph.edge_storage.at(arc.edge);
    return Neighbor<EdgeData, VertexIndex>{graph.edge_storage.id_at(arc.edge), arc.to, record.data};
}

} // namespace graph
