#include "search/csr_problem.hpp"
#include "search/relaxed_potential.hpp"
#include "search/search_solver.hpp"

#include "graph_test_support.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <random>
#include <vector>

int main() {
    return graph_tests::run([] {
        using namespace search;
        using graph_tests::expect;
        const std::vector<LabArc> arcs{{0, 1, 20, 60}, {1, 3, 21, 60}, {0, 2, 30, 1}, {2, 3, 31, 1}};
        const std::vector<RelaxedArc> relaxed{{0, 1, 60}, {1, 3, 60}, {0, 2, 1}, {2, 3, 1}};
        const auto h = relaxed_potential(5, 3, relaxed);
        expect(h == std::vector<std::uint64_t>{2, 60, 1, 0, 0}, "directed portal-safe lower bounds");
        std::vector<SearchEvent<std::uint64_t>> baseline;
        for (const auto backend : {LabBackend::Adjacency, LabBackend::EdgeList, LabBackend::Csr}) {
            LabGraph graph(5, arcs, backend);
            LabProblem problem{graph, 0, 3};
            SearchSolver<std::uint32_t, std::uint64_t> solver;
            std::vector<SearchEvent<std::uint64_t>> events;
            const SearchObserver<std::uint64_t> observer{&events, [](void* context, const auto& event) {
                static_cast<std::vector<SearchEvent<std::uint64_t>>*>(context)->push_back(event);
            }};
            const auto found = solver.a_star(problem, [&](StateIndex i) { return h.at(i); }, {}, observer);
            const auto reference = solver.dijkstra(problem);
            expect(found.cost == 2 && found.path == std::vector<std::uint32_t>{30, 31}
                && found.path == reference.path, "exact shortcut route independent of layout");
            expect(std::ranges::any_of(events, [](const auto& event) {
                return event.kind == SearchEventKind::Relaxed && event.transition_id == 30;
            }), "relaxed event identifies selected edge");
            expect(events.back().kind == SearchEventKind::Finished && events.back().status == SearchStatus::Found,
                "trace reports terminal state");
            const auto pops = std::ranges::count(events, SearchEventKind::QueuePop, &SearchEvent<std::uint64_t>::kind);
            expect(static_cast<std::size_t>(pops) == found.metrics.queue_pops, "observer and counters agree");
            if (baseline.empty()) baseline = events;
            else {
                expect(events.size() == baseline.size(), "layout preserves trace length");
                for (std::size_t i = 0; i < events.size(); ++i)
                    expect(events[i].kind == baseline[i].kind && events[i].state == baseline[i].state,
                        "layout preserves trace order");
            }
            events.clear();
            const auto stopped = solver.dijkstra(problem, {.max_expansions = 0}, observer);
            expect(stopped.status == SearchStatus::BudgetExceeded && events.back().status == stopped.status,
                "budget trace records failure");
        }

        std::mt19937 random(510);
        constexpr StateIndex size = 9;
        constexpr std::uint64_t inf = 1000;
        for (int sample = 0; sample < 24; ++sample) {
            std::array<std::array<std::uint64_t, size>, size> distances;
            for (StateIndex i = 0; i < size; ++i) {
                distances[i].fill(inf);
                distances[i][i] = 0;
            }
            std::vector<LabArc> small;
            std::vector<RelaxedArc> optimistic;
            for (StateIndex a = 0; a < size; ++a) for (StateIndex b = 0; b < size; ++b) {
                if (random() % 4 != 0) continue;
                const std::uint64_t w = random() % 22;
                small.push_back({a, b, static_cast<std::uint32_t>(small.size()), w});
                optimistic.push_back({a, b, w / 2});
                distances[a][b] = std::min(distances[a][b], w);
            }
            for (StateIndex k = 0; k < size; ++k) for (StateIndex a = 0; a < size; ++a)
                for (StateIndex b = 0; b < size; ++b)
                    distances[a][b] = std::min(distances[a][b], distances[a][k] + distances[k][b]);
            LabGraph graph(size, small, LabBackend::Csr);
            SearchSolver<std::uint32_t, std::uint64_t> solver;
            for (StateIndex goal = 0; goal < size; ++goal) {
                const auto h = relaxed_potential(size, goal, optimistic);
                for (StateIndex from = 0; from < size; ++from) {
                    LabProblem problem{graph, from, goal};
                    const auto result = solver.a_star(problem, [&](StateIndex n) { return h[n]; });
                    expect(h[from] <= distances[from][goal], "lower than independent exact cost");
                    expect(result.is_found() == (distances[from][goal] < inf), "Floyd reachability");
                    if (result.is_found()) expect(result.cost == distances[from][goal], "Floyd optimal cost");
                }
            }
        }
    });
}
