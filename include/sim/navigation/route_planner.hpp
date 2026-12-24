#pragma once

#include "sim/navigation/route.hpp"
#include "sim/navigation/navigation_network.hpp"
#include "search/types.hpp"
#include <functional>
#include <limits>
#include <optional>
#include <vector>

namespace sim {

enum class RouteCoverage {
    NotSearched,
    Exhausted,
    SampleLimit,
    BudgetLimit,
    Interrupted,
};

enum class RouteRefusal {
    None,
    ResourceLimited,
    HierarchyInapplicable,
    HierarchyUnpayable,
};

struct RouteSearchDiagnostics {
    std::optional<search::YenStatus> outcome;
    std::size_t expanded{};
    std::optional<search::SearchStatus> status;
    RouteCoverage coverage{RouteCoverage::NotSearched};
    RouteRefusal refusal{RouteRefusal::None};
    std::size_t examined{}, resource_rejected{}, resource_edges_filtered{};
    RouteRefusal hierarchy_refusal{RouteRefusal::None};
};

const char* route_search_error(const RouteSearchDiagnostics& search);

struct RoutePreviewResult {
    bool success{false};
    std::string error;
    std::vector<Route> routes;
    std::optional<search::SearchStatus> search_status{};
    std::size_t expanded{};
    RouteSearchDiagnostics search{};
};

class RoutePlanner {
public:
    Route find_route(
        const NavigationNetwork& graph,
        std::uint32_t start_node_id,
        std::uint32_t target_node_id
    ) const;

    std::vector<Route> find_routes(
        const NavigationView& view,
        std::uint32_t start_node_id,
        std::uint32_t target_node_id,
        RouteCostMode mode = RouteCostMode::Balanced,
        std::size_t maximum_routes = 3,
        travel::Resources available = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max()},
        const std::function<bool(const RouteEdge&)>& allow_edge = {},
        search::SearchLimits limits = {},
        RouteSearchDiagnostics* diagnostics = nullptr,
        bool conservative = false
    ) const;
};

travel::Profile travel_profile(RouteCostMode mode);

} // namespace sim
