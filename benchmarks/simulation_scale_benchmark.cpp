#include <sim/event_scheduler.hpp>
#include <containers/binary_heap.hpp>
#include <travel/executor.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <random>
#include <queue>
#include <string_view>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using Arrival = std::pair<sim::SimTick, std::uint32_t>;

struct Departure {
    std::uint32_t ship;
    travel::TransitId token;
    sim::SimTick due;
};

struct Sample {
    std::int64_t elapsed_us;
    std::size_t visits{};
    std::vector<Arrival> arrivals;
};

Sample measure(std::uint32_t count, std::uint32_t seed, bool scheduled, bool burst) {
    travel::Network network;
    travel::Executor executor;
    const auto source = network.add_vertex();
    const auto target = network.add_vertex();
    const travel::Link corridor{travel::Passage::Corridor, 0, true, true, {1, {1, 5}, 0}};
    const auto edge = network.add_edge(source, target, corridor);
    std::mt19937 rng(seed);
    for (std::uint32_t id = 1; id <= count; ++id) {
        if (!executor.add_ship(id, source, {6, 9})
            || executor.request(network, id, {edge, source, target, {}}, {}) != travel::Outcome::Waiting) {
            throw std::logic_error("failed fleet initialisation");
        }
    }

    // Списание выполняет Travel Executor. Дальние дедлайны стенда задают
    // задержку доставки уже допустимого прибытия до заданного времени.
    std::vector<Departure> departures;
    const auto admitted = executor.admit(network, 0);
    sim::SimTick horizon{};
    departures.reserve(count);
    for (const auto& [id, outcome] : admitted) {
        if (outcome != travel::Outcome::Accepted) throw std::logic_error("corridor must admit");
        const auto& transit = *executor.ship(id).transit;
        const auto due = transit.arrival + 12'000 + (burst ? 0 : rng() % 1200);
        horizon = std::max(horizon, due);
        departures.push_back({static_cast<std::uint32_t>(id), transit.id, due});
    }
    const auto started = Clock::now();
    Sample result;
    result.arrivals.reserve(count);
    const auto arrive = [&](const Departure& d, sim::SimTick now) {
        if (executor.arrive(d.ship, d.token, now, true) != travel::Outcome::Arrived) {
            throw std::logic_error("invalid arrival");
        }
        result.arrivals.emplace_back(now, d.ship);
    };
    if (scheduled) {
        sim::EventScheduler queue;
        for (const auto& d : departures) queue.schedule(0, d.due, sim::ScheduledKind::TransitExit, d.ship, d.token);
        while (const auto due = queue.next_due()) {
            const auto next = queue.pop_due(*due).value();
            ++result.visits;
            arrive({next.ship, next.operation, next.due}, *due);
        }
    } else {
        for (sim::SimTick now = 0; now <= horizon; ++now) {
            for (const auto& departure : departures) {
                ++result.visits;
                if (departure.due == now) arrive(departure, now);
            }
        }
    }
    result.elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - started).count();
    if (result.arrivals.size() != count) throw std::logic_error("incomplete arrival set");
    for (const auto& d : departures) {
        const auto& ship = executor.ship(d.ship);
        if (ship.position != target || ship.transit || ship.resources.fuel_kg != 5 || ship.resources.energy_j != 4) {
            throw std::logic_error("arrival changed resources or destination");
        }
    }
    return result;
}

void compare_queues() {
    using Key = std::pair<sim::SimTick, sim::ScheduleId>;
    std::cout << "size,seed,rep,backend,elapsed_us,accepted\n";
    for (const std::size_t count : {100U, 1'000U, 10'000U, 100'000U}) {
        for (unsigned rep = 0; rep < 6; ++rep) {
            const unsigned seed = 539 + rep;
            std::mt19937 rng(seed);
            std::vector<Key> input, reference;
            input.reserve(count);
            for (std::size_t i = 0; i < count; ++i) input.emplace_back(rng() % 1200, i);
            reference = input;
            std::sort(reference.begin(), reference.end());
            const auto time = [&](std::string_view name, auto run) {
                std::vector<Key> output;
                output.reserve(input.size());
                const auto started = Clock::now();
                run(output);
                const auto elapsed =
                    std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - started).count();
                if (output != reference) throw std::logic_error("wrong queue order");
                std::cout << count << ',' << seed << ',' << rep << ',' << name << ',' << elapsed
                          << ',' << output.size() << '\n';
            };
            const auto custom = [&](auto& out) {
                containers::BinaryMinHeap<Key> queue;
                for (auto k : input) queue.push(k);
                while (!queue.empty()) out.push_back(queue.pop());
            };
            const auto standard = [&](auto& out) {
                std::priority_queue<Key, std::vector<Key>, std::greater<Key>> queue;
                for (auto k : input) queue.push(k);
                while (!queue.empty()) {
                    out.push_back(queue.top());
                    queue.pop();
                }
            };
            if (rep % 2 == 0) {
                time("BinaryMinHeap", custom);
                time("std::priority_queue", standard);
            } else {
                time("std::priority_queue", standard);
                time("BinaryMinHeap", custom);
            }
            if (count <= 1000) time("linear", [&](auto& out) {
                auto copy = input;
                while (!copy.empty()) {
                    const auto next = std::min_element(copy.begin(), copy.end());
                    out.push_back(*next);
                    copy.erase(next);
                }
            });
        }
    }
}

}

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--queues") {
        compare_queues();
        return 0;
    }
    if (argc != 1) return 1;
    std::cout << "profile,ships,seed,rep,mode,elapsed_us,visited_slots,arrivals\n";
    for (const auto count : {100U, 1'000U, 10'000U}) {
        for (const bool burst : {false, true}) {
            for (unsigned rep = 0; rep < 6; ++rep) {
                const auto seed = 539 + rep;
                const auto first = measure(count, seed, rep % 2, burst);
                const auto second = measure(count, seed, !(rep % 2), burst);
                if (first.arrivals != second.arrivals) throw std::logic_error("different event order");
                const auto print = [&](const Sample& sample, bool scheduled) {
                    std::cout << (burst ? "burst" : "spread") << ',' << count << ',' << seed << ','
                              << rep << ',' << (scheduled ? "scheduled" : "scan") << ',' << sample.elapsed_us
                              << ',' << sample.visits << ',' << sample.arrivals.size() << '\n';
                };
                print(first, rep % 2);
                print(second, !(rep % 2));
            }
        }
    }
}
