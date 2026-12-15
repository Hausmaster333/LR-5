#include <ecs/ecs.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

struct Position { std::uint32_t x; };
struct Velocity { std::uint32_t dx; };
using Sum = std::uint64_t;
constexpr unsigned seed = 42;

Sum key(ecs::Entity e) {
    return (Sum{e.generation} << 32) | e.index;
}

template <class Run>
void measure(unsigned n, unsigned density, const char* algorithm, unsigned operations,
             Sum expected, Run run) {
    using Clock = std::chrono::steady_clock;
    if (run() != expected) {
        throw std::runtime_error(algorithm);
    }
    std::array<double, 9> samples{};
    for (double& sample : samples) {
        const auto start = Clock::now();
        const Sum result = run();
        sample = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
        if (result != expected) {
            throw std::runtime_error(algorithm);
        }
    }
    std::sort(samples.begin(), samples.end());
    std::cout << seed << ',' << n << ',' << density << ',' << algorithm << ',' << operations
              << ',' << expected << ',' << samples.front() << ',' << samples[samples.size() / 2]
              << ',' << samples.back() << '\n';
}

void compare(unsigned n, unsigned density) {
    std::mt19937 rng(seed);
    ecs::Registry registry;
    std::vector<ecs::Entity> ids;
    std::unordered_map<Sum, Velocity> velocities;
    std::vector<std::pair<ecs::Entity, Velocity>> linear;
    const unsigned count = n * density / 100;
    ids.reserve(n);
    velocities.reserve(count);
    linear.reserve(count);
    Sum lookup_sum = 0;
    Sum join_sum = 0;
    for (unsigned i = 0; i < n; ++i) {
        ids.push_back(registry.create());
        registry.emplace<Position>(ids.back(), Position{ids.back().index});
    }
    std::shuffle(ids.begin(), ids.end(), rng);
    for (unsigned i = 0; i < count; ++i) {
        const auto e = ids[i];
        const Velocity v{i + 1};
        registry.emplace<Velocity>(e, v);
        velocities.emplace(key(e), v);
        linear.emplace_back(e, v);
        lookup_sum += v.dx;
        join_sum += e.index + v.dx;
    }

    std::shuffle(ids.begin(), ids.end(), rng);
    if (n <= 10000) {
        measure(n, density, "linear_lookup", n, lookup_sum, [&] {
            Sum sum = 0;
            for (auto e : ids) {
                const auto it = std::find_if(linear.begin(), linear.end(),
                                             [e](auto item) { return item.first == e; });
                if (it != linear.end()) {
                    sum += it->second.dx;
                }
            }
            return sum;
        });
    }
    measure(n, density, "hash_lookup", n, lookup_sum, [&] {
        Sum sum = 0;
        for (auto e : ids) {
            if (const auto it = velocities.find(key(e)); it != velocities.end()) {
                sum += it->second.dx;
            }
        }
        return sum;
    });
    measure(n, density, "ecs_lookup", n, lookup_sum, [&] {
        Sum sum = 0;
        for (auto e : ids) {
            if (const auto* v = registry.try_get<Velocity>(e)) {
                sum += v->dx;
            }
        }
        return sum;
    });
    measure(n, density, "full_join", n, join_sum, [&] {
        Sum sum = 0;
        for (auto [e, p] : registry.view<Position>()) {
            if (const auto* v = registry.try_get<Velocity>(e)) {
                sum += p.x + v->dx;
            }
        }
        return sum;
    });
    measure(n, density, "min_pool_join", count, join_sum, [&] {
        Sum sum = 0;
        for (auto [e, p, v] : registry.view<Position, Velocity>()) {
            sum += p.x + v.dx;
        }
        return sum;
    });
    measure(n, density, "remove_reinsert", count, lookup_sum, [&] {
        Sum sum = 0;
        for (unsigned i = 0; i < count; ++i) {
            const auto e = linear[i].first;
            const Velocity old = registry.get<Velocity>(e);
            registry.remove<Velocity>(e);
            sum += registry.emplace<Velocity>(e, old).dx;
        }
        return sum;
    });
}

} // namespace

int main() {
    std::cout << "seed,n,density_pct,algorithm,operations,checksum,min_us,median_us,max_us\n";
    for (unsigned n : {1000u, 10000u, 100000u, 1000000u}) {
        for (unsigned density : {1u, 10u, 50u, 100u}) {
            compare(n, density);
        }
    }
}
