#pragma once

#include <graph/graph.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace sim {

struct HierarchyNode {
    std::uint32_t node{};
    std::uint32_t cluster{};
    bool operator==(const HierarchyNode&) const = default;
};

struct HierarchyEdge {
    graph::EdgeId edge{};
    std::uint32_t from{};
    std::uint32_t to{};
    double cost{};
    bool operator==(const HierarchyEdge&) const = default;
};

struct HierarchySnapshot {
    std::vector<HierarchyNode> nodes;
    std::vector<HierarchyEdge> edges;
    std::uint64_t revision{};
    std::uint64_t context{};
    bool single_label_safe{true};
    bool operator==(const HierarchySnapshot&) const = default;
};

enum class HierarchyStatus {
    Found,
    NoPath,
    Fallback,
};

struct HierarchyResult {
    HierarchyStatus status = HierarchyStatus::Fallback;
    std::vector<graph::EdgeId> edges;
    double cost{};
    std::size_t abstract_expanded{};
    std::size_t local_expanded{};
    bool snapshot_reused{};
    std::size_t portal_count{};
    std::size_t cached_sources{};
};

class HierarchicalNavigation {
    private:
        struct Index;
        std::unique_ptr<Index> index;

    public:
        HierarchicalNavigation();
        ~HierarchicalNavigation();
        HierarchicalNavigation(HierarchicalNavigation&&) noexcept;
        HierarchicalNavigation& operator=(HierarchicalNavigation&&) noexcept;
        HierarchyResult find(const HierarchySnapshot& snapshot, std::uint32_t start, std::uint32_t target);
        void clear() noexcept;
};

} // namespace sim
