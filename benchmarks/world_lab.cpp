#include "worldgen/connectivity.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

int main() {
    using Clock = std::chrono::steady_clock;
    std::cout << "systems,backend,sample,elapsed_ns,queries,checksum\n";
    for (const std::size_t count : {256U, 1024U}) {
        const auto world = worldgen::generate({}, {0x4e45585553ULL, 1, count, 12, 1800});
        std::vector<spatial::Item> points;
        spatial::SpatialHashGrid grid(300);
        for (const auto& object : world.systems) {
            points.push_back(object.location);
            grid.upsert(object.location.id, object.location.point);
        }
        const spatial::KdTree tree(points);
        constexpr std::array names{"grid", "kd", "brute"};
        constexpr std::size_t queries = 128;
        constexpr double radius = 600;
        std::uint64_t reference{};
        for (unsigned sample = 0; sample <= 7; ++sample) {
            for (unsigned offset = 0; offset < names.size(); ++offset) {
                const auto method = (offset + sample) % names.size();
                const auto started = Clock::now();
                std::uint64_t sum{};
                for (std::size_t i = 0; i < queries; ++i) {
                    const auto p = points[(i * 17) % points.size()].point;
                    auto consume = [&](auto id) { sum = sum * 131 + id + 1; };
                    if (method == 0)
                        for (auto item : grid.query_radius(p, radius)) consume(item.id);
                    else if (method == 1)
                        for (auto item : tree.query_radius(p, radius)) consume(item.id);
                    else
                        for (auto item : points)
                            if (spatial::distance_squared(p, item.point) <= radius * radius) consume(item.id);
                    sum = sum * 131;
                }
                const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - started).count();
                if (!sample && !offset) reference = sum;
                if (sum != reference) throw std::runtime_error("spatial benchmark mismatch");
                if (sample) std::cout << count << ',' << names[method] << ',' << sample << ',' << elapsed
                    << ',' << queries << ',' << sum << '\n';
            }
        }
    }
}
