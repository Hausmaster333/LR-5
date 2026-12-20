#include "graph_test_support.hpp"
#include <sim/strategy_scenario.hpp>
#include <algorithm>
#include <cstdlib>
#include <new>

namespace sim {
struct AgentAssignmentTestAccess {
    static bool allocating_awake_entry(const AgentSimulation &controller, std::uint32_t ship) noexcept {
        const auto &roster = controller.runtime.agents();
        const auto *agent = roster.find(ship);
        if (!agent || !agent->scene || !controller.logistics.busy(ship) || !controller.missions.contains(ship) ||
            controller.awake.contains(ship))
            return false;
        const auto [first, last] = roster.by_scene.equal_range(*agent->scene);
        return std::any_of(first, last, [&](const auto &entry) { return entry.second == ship; });
    }
    static bool preparing_existing(const AgentSimulation &controller, std::uint32_t ship) noexcept {
        return controller.logistics.busy(ship) && controller.missions.contains(ship) &&
               controller.runtime.agents().find(ship);
    }
    static bool clean(const AgentSimulation &controller, std::uint32_t ship) noexcept {
        const auto &roster = controller.runtime.agents();
        return !controller.logistics.busy(ship) && !controller.missions.contains(ship) &&
               !roster.find(ship) && !controller.awake.contains(ship) &&
               !controller.sleeps.contains(ship) && controller.strategy_queue.empty() &&
               std::ranges::none_of(roster.by_scene, [ship](const auto &entry) { return entry.second == ship; }) &&
               std::ranges::none_of(controller.waking, [ship](const auto &entry) { return entry.second == ship; });
    }
};
} // namespace sim

namespace {
thread_local const sim::AgentSimulation *observed{};
thread_local std::uint32_t observed_ship{};
thread_local bool injected{};
thread_local bool existing_agent{};
} // namespace

void *operator new(std::size_t size) {
    if (observed &&
        (existing_agent ? sim::AgentAssignmentTestAccess::preparing_existing(*observed, observed_ship)
                        : sim::AgentAssignmentTestAccess::allocating_awake_entry(*observed, observed_ship))) {
        observed = nullptr;
        injected = true;
        throw std::bad_alloc();
    }
    if (auto *memory = std::malloc(size == 0 ? 1 : size))
        return memory;
    throw std::bad_alloc();
}
// Непереброшенные nothrow-формы libstdc++ иначе могли бы вернуть блок
// стандартного operator new, который освобождается нашим sized delete.
void *operator new[](std::size_t size) { return ::operator new(size); }
void *operator new(std::size_t size, const std::nothrow_t &) noexcept {
    try {
        return ::operator new(size);
    } catch (const std::bad_alloc &) {
        return nullptr;
    }
}
void *operator new[](std::size_t size, const std::nothrow_t &tag) noexcept { return ::operator new(size, tag); }
void operator delete(void *memory) noexcept { std::free(memory); }
void operator delete(void *memory, std::size_t) noexcept { ::operator delete(memory); }
void operator delete(void *memory, const std::nothrow_t &) noexcept { ::operator delete(memory); }
void operator delete[](void *memory) noexcept { ::operator delete(memory); }
void operator delete[](void *memory, std::size_t) noexcept { ::operator delete(memory); }
void operator delete[](void *memory, const std::nothrow_t &) noexcept { ::operator delete(memory); }

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        sim::Simulation world(871);
        sim::AgentSimulation controller(world, {24, true, true});
        const auto example = sim::create_strategy_scenario(world, controller);
        expect(!controller.inspect(example.ship), "T35 prior to assignment no agent");
        const auto id = controller.submit_delivery(example.ship, example.source, example.target, 1);
        observed_ship = example.ship;
        observed = &controller;
        bool threw = false;
        try {
            controller.tick(world.tick());
        } catch (const std::bad_alloc &) {
            threw = true;
        }
        observed = nullptr;
        expect(threw && injected, "T35 exception after real mission and roster insertion");
        expect(sim::AgentAssignmentTestAccess::clean(controller, example.ship),
               "T35 no orphan roster, mission, commitment, schedule or queued command");
        expect(controller.delivery_order(id)->status == sim::DeliveryStatus::Denied &&
                   controller.depots().at(example.source).stock == 16 &&
                   controller.depots().at(example.source).reserved_out == 0 &&
                   controller.depots().at(example.target).reserved_in == 0 && controller.can_dispatch(example.ship),
               "T35 unchanged balances, terminal refusal and dispatchability");
        world.step(sim::constants::fixed_time_step, {});
        const auto retry = controller.submit_delivery(example.ship, example.source, example.target, 1);
        controller.tick(world.tick());
        expect(controller.delivery_order(retry)->status == sim::DeliveryStatus::Reserved,
               "T35 valid retry after actual partial-assignment failure");
        for (unsigned i = 0; i < 12000 && controller.delivery_order(retry)->status != sim::DeliveryStatus::Delivered;
             ++i) {
            world.step(sim::constants::fixed_time_step, {});
            controller.tick(world.tick());
        }
        expect(controller.delivery_order(retry)->status == sim::DeliveryStatus::Delivered,
               "T35 create a real existing agent with terminal history");
        const auto prior = controller.inspect(example.ship)->permit;
        const auto reverse = controller.submit_delivery(example.ship, example.target, example.source, 1);
        world.step(sim::constants::fixed_time_step, {});
        observed = &controller;
        existing_agent = true;
        injected = false;
        try {
            controller.tick(world.tick());
        } catch (const std::bad_alloc &) {
        }
        observed = nullptr;
        expect(injected && controller.inspect(example.ship)->permit == prior &&
                   controller.delivery_order(reverse)->status == sim::DeliveryStatus::Denied &&
                   controller.delivery_order(retry)->status == sim::DeliveryStatus::Delivered &&
                   controller.depots().at(example.source).reserved_in == 0 &&
                   controller.depots().at(example.target).reserved_out == 0 &&
                   controller.depots().at(example.target).stock == 1 && controller.can_dispatch(example.ship),
               "T35 existing mission and scheduling stay intact when preparing its replacement fails");
    });
}
