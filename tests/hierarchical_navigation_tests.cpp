#include <sim/navigation/hierarchical_navigation.hpp>

#include <algorithm>
#include <array>
#include <random>
#include <stdexcept>

namespace {

void require(bool condition) {
    if (!condition) throw std::runtime_error("hierarchical navigation mismatch");
}

void targeted() {
    using namespace sim;
    HierarchySnapshot snapshot;
    snapshot.nodes = {{10, 1}, {20, 1}, {30, 2}, {40, 2}, {50, 1}};
    snapshot.edges = {{{1}, 10, 20, 13}, {{2}, 10, 20, 11}, {{3}, 20, 30, 1},
                      {{4}, 30, 40, 0}, {{5}, 40, 50, 1}, {{6}, 20, 50, 80}};
    HierarchicalNavigation navigation;
    const auto first = navigation.find(snapshot, 10, 50);
    require(first.status == HierarchyStatus::Found && first.cost == 13 && !first.snapshot_reused);
    require(first.edges == std::vector<graph::EdgeId>{{2}, {3}, {4}, {5}});
    require(navigation.find(snapshot, 10, 50).snapshot_reused);
    require(navigation.find(snapshot, 50, 10).status == HierarchyStatus::NoPath);
    require(navigation.find(snapshot, 10, 10).edges.empty());
    snapshot.edges.erase(snapshot.edges.begin() + 1);
    const auto changed = navigation.find(snapshot, 10, 50);
    require(!changed.snapshot_reused && changed.cost == 15 && changed.edges.front() == graph::EdgeId{1});
    snapshot.edges.front().cost = 0.1;
    require(navigation.find(snapshot, 10, 50).status == HierarchyStatus::Fallback);
    snapshot.edges.front().cost = 1;
    snapshot.single_label_safe = false;
    require(navigation.find(snapshot, 10, 50).status == HierarchyStatus::Fallback);
}

void against_floyd_warshall() {
    using namespace sim;
    std::mt19937 random(5871);
    constexpr unsigned size = 14;
    constexpr unsigned infinity = 100000;
    for (unsigned sample = 0; sample < 150; ++sample) {
        HierarchySnapshot snapshot;
        std::array<std::array<unsigned, size>, size> oracle;
        for (unsigned i = 0; i < size; ++i) {
            oracle[i].fill(infinity);
            oracle[i][i] = 0;
            snapshot.nodes.push_back({i, static_cast<unsigned>(random() % 5)});
        }
        for (unsigned edge = 0; edge < 45; ++edge) {
            const auto from = static_cast<unsigned>(random() % size);
            const auto to = static_cast<unsigned>(random() % size);
            const auto cost = static_cast<unsigned>(random() % 10);
            snapshot.edges.push_back({{edge}, from, to, static_cast<double>(cost)});
            oracle[from][to] = std::min(oracle[from][to], cost);
        }
        for (unsigned k = 0; k < size; ++k)
            for (unsigned i = 0; i < size; ++i)
                for (unsigned j = 0; j < size; ++j)
                    oracle[i][j] = std::min(oracle[i][j], oracle[i][k] + oracle[k][j]);
        HierarchicalNavigation navigation;
        for (unsigned i = 0; i < size; ++i) {
            for (unsigned j = 0; j < size; ++j) {
                const auto result = navigation.find(snapshot, i, j);
                if (oracle[i][j] == infinity) {
                    require(result.status == HierarchyStatus::NoPath);
                    continue;
                }
                require(result.status == HierarchyStatus::Found && result.cost == oracle[i][j]);
                double sum = 0.0;
                auto next = i;
                for (const auto edge : result.edges) {
                    const auto& arc = snapshot.edges.at(edge.value);
                    require(arc.from == next);
                    next = arc.to;
                    sum += arc.cost;
                }
                require(next == j && sum == result.cost);
            }
        }
    }
}

} // namespace

int main() {
    targeted();
    against_floyd_warshall();
}
