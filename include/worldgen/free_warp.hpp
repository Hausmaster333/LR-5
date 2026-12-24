#pragma once

#include "spatial/index.hpp"
#include "worldgen/warp_types.hpp"

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <variant>
#include <optional>
#include <cmath>
#include <vector>

namespace worldgen {

struct WarpPoint {
    spatial::Item position;
    std::uint32_t scope{};
};

// Проверка выбранной пары не требует построения индекса всей сцены.
inline std::optional<FreeWarpLeg> quote_warp(WarpScale scale, WarpPoint start, WarpPoint end,
    FreeWarpProfile profile, travel::Resources reserves) {
    if (start.scope != end.scope || start.position.id == end.position.id ||
        !(profile.range > 0 && profile.range <= 2.0e12) || !(profile.units_per_second > 0) ||
        !std::isfinite(profile.units_per_second) || !travel::valid_quantity(profile.joules_per_unit) ||
        !spatial::valid(start.position.point) || !spatial::valid(end.position.point)) return {};
    const auto squared = spatial::distance_squared(start.position.point, end.position.point);
    if (squared == 0 || squared > profile.range * profile.range) return {};
    const auto distance = std::sqrt(squared);
    const auto duration = travel::duration_ticks(distance / profile.units_per_second);
    const travel::Resources use{0, distance * profile.joules_per_unit};
    if (!duration || !travel::can_pay(reserves, use)) return {};
    const auto quote = travel::TravelModel::estimate(
        {travel::Passage::Corridor, 0, true, true, {*duration, use, 0}}, {});
    if (!quote) return {};
    return FreeWarpLeg{scale, start.scope, start.position.id, end.position.id, *quote};
}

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
                if (auto leg = quote_warp(scale, start, {end, scope}, profile, reserves))
                    result.push_back(*leg);
            }
            return result;
        }
};

} // namespace worldgen
