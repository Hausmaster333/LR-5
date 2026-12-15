#pragma once

#include <cstdint>

namespace graph {

struct VertexId {
    std::uint32_t value;

    bool operator==(const VertexId&) const = default;
};

struct EdgeId {
    std::uint32_t value;

    bool operator==(const EdgeId&) const = default;
};

using VertexIndex = std::uint32_t;

struct EmptyData {};

struct Endpoints {
    VertexId from;
    VertexId to;

    bool operator==(const Endpoints&) const = default;
};

template <class EdgeData>
struct EdgeView {
    EdgeId id;
    VertexId from;
    VertexId to;
    const EdgeData& data;
};

template <class EdgeData, class To>
struct Neighbor {
    EdgeId id;
    To to;
    const EdgeData& data;
};

} // namespace graph
