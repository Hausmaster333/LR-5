#pragma once

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace graph {

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
DirectedGraph<EdgeData, VertexData>::Vertex::Vertex(VertexData&& new_data)
    : data(std::move_if_noexcept(new_data)) {}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
auto DirectedGraph<EdgeData, VertexData>::location_of(EdgeId id) const -> const EdgeLocation& {
    if (!contains_edge(id)) {
        throw std::out_of_range("DirectedGraph: unknown edge ID");
    }
    return edge_locations[id.value];
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
VertexId DirectedGraph<EdgeData, VertexData>::add_vertex(VertexData data) {
    return vertex_storage.emplace(std::move(data));
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
void DirectedGraph<EdgeData, VertexData>::remove_vertex(VertexId id) {
    auto& record = vertex_storage.get(id);
    while (!record.incoming.empty()) {
        remove_edge(record.incoming.back());
    }
    while (!record.outgoing.empty()) {
        remove_edge(record.outgoing.back().id);
    }

    if (const auto moved = vertex_storage.remove(id)) {
        // Таблица вершин уже обновлена, поэтому этот поиск работает и для петли.
        for (const auto incoming_id : vertex_storage.at(moved->to).incoming) {
            const auto& location = edge_locations[incoming_id.value];
            vertex_storage.get(location.from).outgoing[location.position].to = moved->to;
        }
    }
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
VertexData& DirectedGraph<EdgeData, VertexData>::vertex(VertexId id) {
    return vertex_storage.get(id).data;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
const VertexData& DirectedGraph<EdgeData, VertexData>::vertex(VertexId id) const {
    return vertex_storage.get(id).data;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
bool DirectedGraph<EdgeData, VertexData>::contains_vertex(VertexId id) const noexcept {
    return vertex_storage.contains(id);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::size_t DirectedGraph<EdgeData, VertexData>::vertex_count() const noexcept {
    return vertex_storage.size();
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
EdgeId DirectedGraph<EdgeData, VertexData>::add_edge(VertexId from, VertexId to, EdgeData data) {
    auto& outgoing = vertex_storage.get(from).outgoing;
    const auto target_index = vertex_storage.index_of(to);
    auto& incoming = vertex_storage.at(target_index).incoming;
    if (edge_locations.size() > std::numeric_limits<std::uint32_t>::max()
        || outgoing.size() >= invalid_position) {
        throw std::length_error("DirectedGraph: edge ID or position limit");
    }

    const EdgeId id{static_cast<std::uint32_t>(edge_locations.size())};
    const auto incoming_size = incoming.size();
    edge_locations.push_back({from, invalid_position});
    try {
        incoming.push_back(id);
        outgoing.emplace_back(id, target_index, std::move_if_noexcept(data));
    } catch (...) {
        if (incoming.size() != incoming_size) {
            incoming.pop_back();
        }
        edge_locations.pop_back();
        throw;
    }
    edge_locations.back().position = static_cast<std::uint32_t>(outgoing.size() - 1);
    ++live_edges;
    return id;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
void DirectedGraph<EdgeData, VertexData>::remove_edge(EdgeId id) {
    const auto location = location_of(id);
    auto& outgoing = vertex_storage.get(location.from).outgoing;
    auto& incoming = vertex_storage.at(outgoing[location.position].to).incoming;

    // Удаление входящих рёбер вершины начинается с конца этого списка.
    const auto entry = std::find(incoming.rbegin(), incoming.rend(), id);
    *entry = incoming.back();
    incoming.pop_back();

    if (location.position != outgoing.size() - 1) {
        outgoing[location.position] = std::move(outgoing.back());
        edge_locations[outgoing[location.position].id.value].position = location.position;
    }
    outgoing.pop_back();
    edge_locations[id.value].position = invalid_position;
    --live_edges;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
EdgeData& DirectedGraph<EdgeData, VertexData>::edge(EdgeId id) {
    const auto& location = location_of(id);
    return vertex_storage.get(location.from).outgoing[location.position].data;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
const EdgeData& DirectedGraph<EdgeData, VertexData>::edge(EdgeId id) const {
    const auto& location = location_of(id);
    return vertex_storage.get(location.from).outgoing[location.position].data;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
bool DirectedGraph<EdgeData, VertexData>::contains_edge(EdgeId id) const noexcept {
    return id.value < edge_locations.size() && edge_locations[id.value].position != invalid_position;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::size_t DirectedGraph<EdgeData, VertexData>::edge_count() const noexcept {
    return live_edges;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
Endpoints DirectedGraph<EdgeData, VertexData>::endpoints(EdgeId id) const {
    const auto& location = location_of(id);
    const auto& record = vertex_storage.get(location.from).outgoing[location.position];
    return {location.from, id_at(record.to)};
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
auto DirectedGraph<EdgeData, VertexData>::vertices() const noexcept -> Vertices {
    return Vertices(*this);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
auto DirectedGraph<EdgeData, VertexData>::edges() const noexcept -> Edges {
    return Edges(*this);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
auto DirectedGraph<EdgeData, VertexData>::neighbors(VertexId id) const -> Neighbors {
    return Neighbors(*this, neighbors_at(index_of(id)));
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
auto DirectedGraph<EdgeData, VertexData>::neighbors_at(VertexIndex index) const -> IndexedNeighbors {
    return IndexedNeighbors(vertex_storage.at(index));
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
VertexIndex DirectedGraph<EdgeData, VertexData>::index_of(VertexId id) const {
    return vertex_storage.index_of(id);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
VertexId DirectedGraph<EdgeData, VertexData>::id_at(VertexIndex index) const {
    return vertex_storage.id_at(index);
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::size_t DirectedGraph<EdgeData, VertexData>::in_degree(VertexId id) const {
    return vertex_storage.get(id).incoming.size();
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::size_t DirectedGraph<EdgeData, VertexData>::out_degree(VertexId id) const {
    return vertex_storage.get(id).outgoing.size();
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
void DirectedGraph<EdgeData, VertexData>::clear() noexcept {
    for (std::size_t position = 0; position < vertex_storage.size(); ++position) {
        for (const auto& record : vertex_storage.at(static_cast<VertexIndex>(position)).outgoing) {
            edge_locations[record.id.value].position = invalid_position;
        }
    }
    vertex_storage.clear();
    live_edges = 0;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
DirectedGraph<EdgeData, VertexData>::Edges::Edges(const DirectedGraph& source) noexcept : graph(source) {}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::optional<EdgeView<EdgeData>> DirectedGraph<EdgeData, VertexData>::Edges::next() {
    while (vertex_position < graph.vertex_count()) {
        const auto index = static_cast<VertexIndex>(vertex_position);
        const auto& outgoing = graph.vertex_storage.at(index).outgoing;
        if (edge_position < outgoing.size()) {
            const auto& record = outgoing[edge_position++];
            return EdgeView<EdgeData>{record.id, graph.id_at(index), graph.id_at(record.to), record.data};
        }
        ++vertex_position;
        edge_position = 0;
    }
    return std::nullopt;
}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
DirectedGraph<EdgeData, VertexData>::IndexedNeighbors::IndexedNeighbors(const Vertex& vertex) noexcept
    : outgoing(vertex.outgoing) {}

template <containers::DenseValue EdgeData, containers::DenseValue VertexData>
std::optional<Neighbor<EdgeData, VertexIndex>> DirectedGraph<EdgeData, VertexData>::IndexedNeighbors::next() {
    if (position == outgoing.size()) {
        return std::nullopt;
    }
    const auto& record = outgoing[position++];
    return Neighbor<EdgeData, VertexIndex>{record.id, record.to, record.data};
}

} // namespace graph
