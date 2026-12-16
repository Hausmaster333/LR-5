#include "worldgen/connectivity.hpp"
#include "worldgen/hybrid_search.hpp"
#include "worldgen/world.hpp"
#include "worldgen/free_warp.hpp"

#include "graph_test_support.hpp"

#include <algorithm>
#include <random>
#include <sstream>
#include <vector>

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        std::istringstream catalog("id,galaxy,x,y,name\n3,1,0,0,Sol\n4,1,1,0,Demo\n5,1,3,0,Test\n6,2,1,0,Other\n");
        const auto systems = worldgen::load_catalog(catalog);
        auto world = worldgen::generate(systems, {13, 1, 0, 0, 4});
        expect(world.connections.size() == 2 && worldgen::components(world) == 2, "separate galaxy, minimum forest");
        auto directed = world;
        directed.connections[0].b_to_a = false;
        const auto facts = worldgen::analyze(directed);
        expect(facts.weak_components == 2 && facts.strong_components == 3 && facts.bridges.size() == 2,
            "one-way gate separates strong, not weak components");
        directed.connections.push_back(directed.connections.front());
        expect(worldgen::analyze(directed).bridges.size() == 1, "parallel link prevents false bridge");
        const auto forest_cost = world.connections[0].distance_squared + world.connections[1].distance_squared;
        expect(forest_cost == 5, "minimum forest weight (enumerated three pairs)");
        world.connections[0].enabled = false;
        expect(worldgen::components(world) == 3, "closed corridor splits forest");
        const auto loop = worldgen::generate(systems, {13, 1, 0, 1, 4});
        expect(loop.connections.size() == 3, "extra edge avoids a bridge in triangle");
        auto a = worldgen::generate(systems, {27, 1, 10, 3, 900});
        auto b = worldgen::generate(systems, {27, 1, 10, 3, 900});
        for (std::size_t i = 0; i < a.systems.size(); ++i) {
            expect(a.systems[i].location.id == b.systems[i].location.id
                && a.systems[i].location.point.x == b.systems[i].location.point.x
                && a.systems[i].location.point.y == b.systems[i].location.point.y, "seed deterministic");
        }
        expect(a.connections.size() == b.connections.size(), "seed fixes edge count");
        for (std::size_t i = 0; i < a.connections.size(); ++i) {
            const auto& left = a.connections[i];
            const auto& right = b.connections[i];
            expect(left.a == right.a && left.b == right.b && left.backbone == right.backbone,
                "seed fixes topology and backbone flags");
        }
        auto shuffled = systems;
        std::ranges::reverse(shuffled);
        const auto reordered = worldgen::generate(shuffled, {27, 1, 10, 3, 900});
        expect(reordered.systems.front().location.id == a.systems.front().location.id
            && reordered.connections.size() == a.connections.size(), "catalog order is incidental");
        const spatial::KdTree empty({});
        expect(empty.nearest({}, 9).empty(), "empty KD query has no sentinel ID");
        const spatial::KdTree ties({{3, {-2, 0}}, {1, {2, 0}}});
        expect(ties.nearest({}, 0).empty() && ties.nearest({}, 8) == std::vector<spatial::Id>({1, 3}),
            "nearest exact ties sorted by ID");
        spatial::SpatialHashGrid border(9);
        border.upsert(1, {-9.01, -9});
        border.upsert(1, {-9, -9});
        expect(border.query_aabb({{-9.1, -9.1}, {-9.001, -8.9}}).empty()
            && border.query_aabb({{-9, -9}, {-9, -9}}).size() == 1, "negative cell boundary and inclusive AABB");
        std::mt19937 random(159);
        spatial::SpatialHashGrid grid(9);
        std::vector<spatial::Item> points;
        for (spatial::Id id = 0; id < 220; ++id) {
            const spatial::Point p{static_cast<double>(random() % 300) - 150,
                static_cast<double>(random() % 300) - 150};
            grid.upsert(id, p);
            points.push_back({id, p});
        }
        expect(grid.erase(110), "grid removal");
        points.erase(points.begin() + 110);
        grid.upsert(19, {-9.01, -9.0});
        points[19].point = {-9.01, -9.0};
        const spatial::KdTree kd(points);
        for (int i = 0; i < 100; ++i) {
            const spatial::Point p{static_cast<double>(random() % 300) - 150,
                static_cast<double>(random() % 300) - 150};
            const double radius = random() % 180;
            std::vector<spatial::Id> reference;
            std::vector<std::pair<double, spatial::Id>> ranked;
            for (auto item : points) {
                const auto dx = item.point.x - p.x;
                const auto dy = item.point.y - p.y;
                const auto d = dx * dx + dy * dy;
                if (d <= radius * radius) reference.push_back(item.id);
                ranked.emplace_back(d, item.id);
            }
            const auto check = [&](const auto& actual) {
                expect(actual.size() == reference.size(), "radius exact size");
                for (std::size_t j = 0; j < reference.size(); ++j) expect(actual[j].id == reference[j], "radius exact IDs");
            };
            check(grid.query_radius(p, radius));
            check(kd.query_radius(p, radius));
            std::ranges::sort(ranked);
            const auto nearest = kd.nearest(p, 7);
            for (std::size_t j = 0; j < nearest.size(); ++j) expect(nearest[j] == ranked[j].second, "KD exact nearest");
        }
        const worldgen::FreeWarpIndex warp(worldgen::WarpScale::Interstellar, 1,
            {{{1, {0, 0}}, 1}, {{2, {3, 4}}, 1}, {{3, {3, 4}}, 2}, {{4, {0, 8}}, 1}});
        const auto candidates = warp.candidates({{1, {0, 0}}, 1}, {6, 2, 4}, {0, 20});
        expect(candidates.size() == 1 && candidates[0].arrival == 2
            && candidates[0].quote.metrics.duration == 300 && candidates[0].quote.metrics.use.energy_j == 20,
            "free warp checks range, scope and charge");

        const worldgen::HybridNetwork hybrid({
            {1, 10, 1, {0, 0}, {0, 0}, false},
            {2, 10, 1, {20, 0}, {0, 0}, true},
            {3, 11, 1, {0, 0}, {4, 0}, true},
            {4, 12, 2, {0, 0}, {5, 0}, true}},
            {{1, 2, graph::EdgeId{7}, {}, {{120, {}, 0}, 1}},
             {3, 4, graph::EdgeId{8}, {}, {{120, {}, 0}, 1}}});
        const worldgen::HybridProfile profile{{0, 1, 1}, {5, 4, 2}};
        const auto mixed = hybrid.search_route(1, 4, profile, {0, 8});
        expect(mixed.is_found() && mixed.cost == 3 && mixed.path.size() == 3
            && mixed.path[0].edge == graph::EdgeId{7}
            && mixed.path[1].implicit->scope == 1
            && mixed.path[2].edge == graph::EdgeId{8}, "lazy explicit–implicit–explicit route");
        expect(!hybrid.search_route(1, 4, profile, {0, 7}).is_found(),
            "implicit edge does not bypass resource requirement or galaxy condition");
    });
}
