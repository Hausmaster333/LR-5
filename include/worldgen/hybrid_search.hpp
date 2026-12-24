#pragma once

#include "search/search_solver.hpp"
#include "worldgen/free_warp.hpp"

#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace worldgen {

struct WarpNode {
    spatial::Id id{};
    std::uint32_t system{};
    std::uint32_t galaxy{};
    spatial::Point local;
    spatial::Point interstellar;
    bool long_range_beacon{};
};

struct HybridLeg {
    spatial::Id from{}, to{};
    std::optional<graph::EdgeId> edge;
    std::optional<FreeWarpLeg> implicit;
    travel::Quote quote;
};

class HybridNetwork {
    public:
        using NearbySystems = std::function<std::vector<std::uint32_t>(std::uint32_t, double)>;
    private:
        std::vector<WarpNode> nodes;
        std::map<spatial::Id, search::StateIndex> by_id;
        std::vector<std::vector<HybridLeg>> fixed;
        std::map<std::uint32_t, FreeWarpIndex> local;
        std::map<std::uint32_t, FreeWarpIndex> distant;
        NearbySystems nearby;
        std::map<std::uint32_t, std::vector<search::StateIndex>> ports;

    public:
        HybridNetwork(std::vector<WarpNode> input, const std::vector<HybridLeg>& explicit_legs,
            NearbySystems systems = {})
            : nodes(std::move(input)), fixed(nodes.size()), nearby(std::move(systems)) {
            if (nodes.size() >= search::invalid_index) throw std::length_error("hybrid nodes");
            std::map<std::uint32_t, std::vector<WarpPoint>> local_points, global_points;
            for (search::StateIndex i = 0; i < nodes.size(); ++i) {
                const auto& node = nodes[i];
                if (!by_id.emplace(node.id, i).second || !spatial::valid(node.local)
                    || !spatial::valid(node.interstellar)) throw std::invalid_argument("hybrid node");
                local_points[node.system].push_back({{node.id, node.local}, node.system});
                if (!node.long_range_beacon) continue;
                if (nearby) ports[node.system].push_back(i);
                else global_points[node.galaxy].push_back({{node.id, node.interstellar}, node.galaxy});
            }
            for (const auto& [scope, points] : local_points)
                if (points.size() > 1) local.try_emplace(scope, WarpScale::Local, scope, points);
            for (const auto& [scope, points] : global_points)
                distant.try_emplace(scope, WarpScale::Interstellar, scope, points);
            for (const auto& leg : explicit_legs) add_leg(leg);
        }

        void add_leg(const HybridLeg& leg) {
            if (!leg.edge || leg.implicit || !by_id.contains(leg.to) || !by_id.contains(leg.from)
                || !travel::valid_quantity(leg.quote.cost) || leg.quote.metrics.duration == 0)
                throw std::invalid_argument("hybrid explicit leg");
            fixed[by_id.at(leg.from)].push_back(leg);
        }

        struct Cursor {
            std::vector<search::SearchStep<HybridLeg, double>> steps;
            std::size_t position{};
            std::optional<search::SearchStep<HybridLeg, double>> next() {
                if (position == steps.size()) return std::nullopt;
                return std::move(steps[position++]);
            }
        };

        struct Problem {
            using Transition = HybridLeg;
            using Cost = double;
            const HybridNetwork& network;
            search::StateIndex from, to;
            HybridProfile profile;
            travel::Resources available;

            search::StateIndex start() const { return from; }
            bool is_goal(search::StateIndex index) const { return index == to; }

            Cursor neighbors(search::StateIndex index) const {
                Cursor result;
                const auto& node = network.nodes.at(index);
                const auto append = [&](HybridLeg leg) {
                    const auto cost = leg.quote.cost;
                    result.steps.push_back({network.by_id.at(leg.to), std::move(leg), cost});
                };
                for (const auto& leg : network.fixed[index])
                    if (travel::can_pay(available, leg.quote.metrics.use)) append(leg);
                const auto generate = [&](const FreeWarpIndex& provider, WarpPoint origin, FreeWarpProfile caps) {
                    for (const auto& leg : provider.candidates(origin, caps, available))
                        append({node.id, leg.arrival, std::nullopt, leg, leg.quote});
                };
                if (auto it = network.local.find(node.system); it != network.local.end())
                    generate(it->second, {{node.id, node.local}, node.system}, profile.local);
                if (!node.long_range_beacon || profile.interstellar.range == 0) return result;
                const WarpPoint origin{{node.id, node.interstellar}, node.galaxy};
                if (!network.nearby) {
                    generate(network.distant.at(node.galaxy), origin, profile.interstellar);
                } else {
                    // Индекс мира знает системы, но выбор портов остаётся в границах карты агента.
                    std::vector<FreeWarpLeg> legs;
                    for (auto system : network.nearby(node.system, profile.interstellar.range)) {
                        const auto found = network.ports.find(system);
                        if (found == network.ports.end()) continue;
                        for (auto pos : found->second) {
                            const auto& to = network.nodes[pos];
                            const WarpPoint end{{to.id, to.interstellar}, to.galaxy};
                            if (auto leg = quote_warp(WarpScale::Interstellar, origin, end,
                                    profile.interstellar, available)) legs.push_back(*leg);
                        }
                    }
                    std::ranges::sort(legs, {}, &FreeWarpLeg::arrival);
                    for (const auto& leg : legs) append({node.id, leg.arrival, std::nullopt, leg, leg.quote});
                }
                return result;
            }
        };

        search::SearchResult<HybridLeg, double> search_route(spatial::Id from, spatial::Id to,
            HybridProfile profile, travel::Resources available, search::SearchLimits limits = {}) const {
            const auto a = by_id.find(from), b = by_id.find(to);
            if (a == by_id.end() || b == by_id.end() || !travel::can_pay(available, {}))
                return {search::SearchStatus::InvalidQuery, {}, {}, {}};
            Problem problem{*this, a->second, b->second, profile, available};
            search::SearchSolver<HybridLeg, double> solver;
            return solver.dijkstra(problem, limits);
        }
};

} // namespace worldgen
