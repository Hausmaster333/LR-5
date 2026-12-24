#include "travel/executor.hpp"

#include "graph_test_support.hpp"

#include <utility>

int main() {
    return graph_tests::run([] {
        using namespace travel;
        using graph_tests::expect;
        Network network;
        const auto a = network.add_vertex();
        const auto b = network.add_vertex();
        const auto gate = network.add_edge(a, b, {Passage::Gate, 1, true, true, {120, {}, 0}});
        const auto corridor = network.add_edge(a, b, {Passage::Corridor, 0, true, true, {60, {0, 5}, 0}});
        const auto low = plan(network, a, b, {}, {0, 4}, 0, 2);
        expect(low.routes.size() == 1 && low.routes[0].legs[0].edge == gate, "resource-feasible alternative");
        const auto rich = plan(network, a, b, {}, {0, 8}, 0, 2);
        expect(rich.routes.size() == 2 && rich.routes[0].legs[0].edge == corridor, "exact parallel edge");

        const auto stopped = plan(network, a, b, {}, {0, 8}, 0, 2, {.max_expansions = 0});
        expect(stopped.outcome == search::YenStatus::BudgetExceeded
            && stopped.metrics.expanded == 0 && stopped.routes.empty(), "zero budget is not no route");
        const auto partial = plan(network, a, b, {}, {0, 8}, 0, 2, {.max_expansions = 1});
        expect(partial.outcome == search::YenStatus::BudgetExceeded && partial.metrics.expanded == 1
            && partial.routes.size() == 1 && partial.routes.front().legs.front().edge == corridor,
            "confirmed candidate survives bounded search");

        Executor executor;
        for (ShipId id = 1; id <= 4; ++id) expect(executor.add_ship(id, a, {0, 8}), "ship registered");
        const auto leg = low.routes[0].legs[0];
        for (auto id : {2, 1})
            expect(executor.request(network, id, leg, {}) == Outcome::Waiting, "request before boundary");
        const auto admitted = executor.admit(network, 10);
        expect(admitted.size() == 2 && executor.ship(1).transit && executor.ship(2).transit &&
            executor.ship(1).transit->id != executor.ship(2).transit->id, "parallel transits");
        const auto active = executor.ship(2).transit->id;
        expect(executor.arrive(2, active, 130, false) == Outcome::Waiting, "unsafe exit waits");
        expect(executor.request(network, 4, leg, {}) == Outcome::Waiting &&
            executor.admit(network, 130).front().second == Outcome::Accepted, "unsafe exit does not block entry");
        expect(executor.request(network, 3, leg, {}) == Outcome::Waiting, "pending request");
        network.edge(gate).open = false;
        const auto denied = executor.admit(network, 130);
        expect(denied.size() == 1 && denied[0] == std::pair{ShipId{3}, Outcome::Replan}, "closure before admission");
        expect(executor.arrive(2, active, 131, true) == Outcome::Arrived
            && executor.ship(2).position == b, "closure does not cancel active transit");
        expect(executor.arrive(2, active, 131, true) == Outcome::Ignored, "duplicate is idempotent");
        expect(executor.ship(3).resources.energy_j == 8, "no debit when denied");

        const auto fallback = rich.routes[0].legs[0];
        expect(executor.request(network, 3, fallback, {}) == Outcome::Waiting, "corridor requested");
        expect(executor.cancel(3) && executor.admit(network, 132).empty(), "cancel before admission");
        expect(executor.ship(3).resources.energy_j == 8, "cancel does not debit");
        expect(executor.request(network, 3, fallback, {}) == Outcome::Waiting, "corridor requested again");
        expect(executor.admit(network, 133)[0].second == Outcome::Accepted, "corridor accepted");
        const auto flight = executor.ship(3).transit->id;
        expect(executor.ship(3).resources.energy_j == 3, "debit on admission");
        expect(executor.arrive(3, flight, 193, false) == Outcome::Waiting
            && executor.arrive(3, flight, 194, true) == Outcome::Arrived
            && executor.ship(3).resources.energy_j == 3, "retry does not debit");
    });
}
