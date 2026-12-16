#pragma once

#include "search/types.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

namespace search {

struct LabArc {
    StateIndex from, to;
    std::uint32_t id;
    std::uint64_t cost;
};

enum class LabBackend {
    EdgeList,
    Adjacency,
    Csr
};

class LabGraph {
    private:
        LabBackend mode;
        StateIndex count;
        std::vector<LabArc> flat;
        std::vector<std::vector<LabArc>> adjacency;
        std::vector<std::size_t> offsets;

    public:
        LabGraph(StateIndex size, std::span<const LabArc> arcs, LabBackend backend)
            : mode(backend), count(size) {
            for (const auto arc : arcs)
                if (arc.from >= count || arc.to >= count) throw std::out_of_range("lab graph arc");
            switch (mode) {
                case LabBackend::EdgeList:
                    flat.assign(arcs.begin(), arcs.end());
                    break;
                case LabBackend::Adjacency:
                    adjacency.resize(count);
                    for (auto arc : arcs) adjacency[arc.from].push_back(arc);
                    break;
                case LabBackend::Csr:
                    offsets.resize(static_cast<std::size_t>(count) + 1);
                    for (auto arc : arcs) ++offsets[static_cast<std::size_t>(arc.from) + 1];
                    for (std::size_t i = 1; i < offsets.size(); ++i) offsets[i] += offsets[i - 1];
                    flat.resize(arcs.size());
                    {
                        auto write = offsets;
                        for (auto arc : arcs) flat[write[arc.from]++] = arc;
                    }
                    break;
            }
        }

        using Transition = std::uint32_t;
        using Cost = std::uint64_t;

        struct Cursor {
            std::span<const LabArc> arcs;
            StateIndex origin;
            std::size_t position{};
            std::size_t* inspections;

            std::optional<SearchStep<Transition, Cost>> next() {
                while (position < arcs.size()) {
                    const auto& arc = arcs[position++];
                    if (inspections) ++*inspections;
                    if (arc.from == origin) return SearchStep<Transition, Cost>{arc.to, arc.id, arc.cost};
                }
                return std::nullopt;
            }
        };

        Cursor neighbors(StateIndex index, std::size_t* inspections = nullptr) const {
            if (index >= count) throw std::out_of_range("lab graph vertex");
            if (mode == LabBackend::Adjacency) return {adjacency[index], index, 0, inspections};
            if (mode == LabBackend::Csr) {
                const auto from = offsets[index], to = offsets[static_cast<std::size_t>(index) + 1];
                return {std::span<const LabArc>(flat).subspan(from, to - from), index, 0, inspections};
            }
            return {flat, index, 0, inspections};
        }
};

struct LabProblem {
    using Transition = LabGraph::Transition;
    using Cost = LabGraph::Cost;
    const LabGraph& graph;
    StateIndex from;
    StateIndex goal;
    std::size_t* inspections{};
    StateIndex start() const { return from; }
    bool is_goal(StateIndex node) const { return node == goal; }
    auto neighbors(StateIndex node) const { return graph.neighbors(node, inspections); }
};

} // namespace search
