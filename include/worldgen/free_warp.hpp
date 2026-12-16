#pragma once

#include "spatial/index.hpp"
#include "travel/model.hpp"

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <variant>
#include <vector>

namespace worldgen {

enum class WarpScale {
    Local,
    Interstellar
};

struct WarpPoint {
    spatial::Item position;
    std::uint32_t scope{};
};

struct FreeWarpLeg {
    WarpScale scale;
    std::uint32_t scope;
    spatial::Id departure;
    spatial::Id arrival;
    travel::Quote quote;
};

struct FreeWarpProfile {
    double range{};
    double units_per_second{};
    double joules_per_unit{};
};

class FreeWarpIndex {
    private:
        WarpScale scale;
        std::uint32_t scope;
        using Index = std::variant<spatial::SpatialHashGrid, spatial::KdTree>;
        Index index;

        static std::vector<spatial::Item> select(std::uint32_t scope, const std::vector<WarpPoint>& points) {
            std::vector<spatial::Item> local;
            for (auto p : points) if (p.scope == scope) local.push_back(p.position);
            return local;
        }

        static Index make_index(WarpScale level, std::vector<spatial::Item> points) {
            if (level == WarpScale::Interstellar) return spatial::KdTree(std::move(points));
            spatial::SpatialHashGrid grid(250);
            for (auto point : points) grid.upsert(point.id, point.point);
            return grid;
        }

    public:
        FreeWarpIndex(WarpScale level, std::uint32_t region, const std::vector<WarpPoint>& points)
            : scale(level), scope(region), index(make_index(level, select(region, points))) {}

        std::vector<FreeWarpLeg> candidates(WarpPoint start, FreeWarpProfile profile,
            travel::Resources reserves) const {
            if (start.scope != scope || !(profile.range >= 0 && profile.range <= 2.0e12)
                || !(profile.units_per_second > 0) || !std::isfinite(profile.units_per_second)
                || !travel::valid_quantity(profile.joules_per_unit)) return {};
            std::vector<FreeWarpLeg> result;
            const auto nearby = std::visit([&](const auto& source) {
                return source.query_radius(start.position.point, profile.range);
            }, index);
            for (const auto end : nearby) {
                if (end.id == start.position.id) continue;
                const auto distance = std::sqrt(spatial::distance_squared(start.position.point, end.point));
                if (distance == 0) continue;
                const auto duration = travel::duration_ticks(distance / profile.units_per_second);
                const travel::Resources use{0, distance * profile.joules_per_unit};
                if (!duration || !travel::can_pay(reserves, use)) continue;
                const auto quote = travel::TravelModel::estimate(
                    {travel::Passage::Corridor, 0, true, true, {*duration, use, 0}}, {});
                if (quote) result.push_back({scale, scope, start.position.id, end.id, *quote});
            }
            return result;
        }
};

} // namespace worldgen
