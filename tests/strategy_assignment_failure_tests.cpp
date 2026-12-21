#include "scenarios/lr5.hpp"
#include "graph_test_support.hpp"
#include <scenarios/strategy.hpp>
#include <algorithm>
#include <new>

namespace sim {
struct AgentAssignmentTestAccess {
    using Stage = AgentSimulation::DispatchStage;
    inline static std::optional<Stage> armed;

    static void arm(AgentSimulation& controller, Stage stage) {
        armed = stage;
        controller.dispatch_fault = [](Stage current) {
            if (armed == current) {
                armed.reset();
                throw std::bad_alloc();
            }
        };
    }

    static bool at_front(const AgentSimulation& controller, std::uint64_t id) {
        return !controller.strategy_queue.empty() && controller.strategy_queue.front().id == id &&
            std::ranges::count(controller.strategy_queue, id, &AgentSimulation::StrategyIntent::id) == 1;
    }

    static bool clean(const AgentSimulation &controller, std::uint32_t ship) noexcept {
        const auto &roster = controller.runtime.agents();
        return !controller.logistics.busy(ship) && !controller.missions.contains(ship) &&
               !roster.find(ship) && !controller.wake_index.contains(ship) && controller.strategy_queue.empty() &&
               roster.indexes_consistent();
    }
};
} // namespace sim

static void before_reservation(sim::AgentAssignmentTestAccess::Stage stage) {
    using Access = sim::AgentAssignmentTestAccess;
    using graph_tests::expect;
    auto world = scenarios::make_lr5_simulation(871);
    sim::AgentSimulation controller(world, {24, true, true});
    const auto fixture = sim::create_strategy_scenario(world, controller);
    const bool deadhead = stage == Access::Stage::Deadhead;
    const auto order = controller.submit_delivery(fixture.ship, deadhead ? fixture.target : fixture.source,
                                                   deadhead ? fixture.source : fixture.target, 1);
    const auto next = controller.submit_delivery(fixture.ship, fixture.source, fixture.target, 1);
    Access::arm(controller, stage);
    bool threw = false;
    try {
        controller.tick(world.tick());
    } catch (const std::bad_alloc&) {
        threw = true;
    }
    expect(threw && !Access::armed && Access::at_front(controller, order) &&
        controller.delivery_order(order)->status == sim::DeliveryStatus::Queued &&
        controller.delivery_order(next)->status == sim::DeliveryStatus::Queued &&
        controller.depots().at(fixture.source).reserved_out == 0 &&
        controller.depots().at(fixture.target).reserved_in == 0 && !controller.inspect(fixture.ship),
        "R2 preparation failure keeps one command at FIFO front without commitment");
    const auto cancellation = controller.cancel_delivery(order);
    expect(cancellation != 0, "R2 queued order still has a cancellable command");
    controller.tick(world.tick());
    expect(Access::at_front(controller, order) &&
        controller.cancellation_receipt(cancellation)->status == sim::CancellationStatus::Queued,
        "R2 same tick does not replay a partially applied phase");
    world.step(sim::constants::fixed_time_step, {});
    controller.tick(world.tick());
    expect(controller.cancellation_receipt(cancellation)->status == sim::CancellationStatus::Applied &&
        controller.delivery_order(order)->status == sim::DeliveryStatus::Cancelled &&
        controller.delivery_order(next)->status == sim::DeliveryStatus::Reserved,
        "R2 next-tick retry respects cancellation and processes next pending order once");
}

static void assignment_rollback(sim::AgentAssignmentTestAccess::Stage stage) {
    using Access = sim::AgentAssignmentTestAccess;
    using graph_tests::expect;
    auto world = scenarios::make_lr5_simulation(871);
    sim::AgentSimulation controller(world, {24, true, true});
    const auto fixture = sim::create_strategy_scenario(world, controller);
    const auto order = controller.submit_delivery(fixture.ship, fixture.source, fixture.target, 1);
    Access::arm(controller, stage);
    bool threw = false;
    try {
        controller.tick(world.tick());
    } catch (const std::bad_alloc&) {
        threw = true;
    }
    expect(threw && !Access::armed && Access::clean(controller, fixture.ship) &&
        controller.delivery_order(order)->status == sim::DeliveryStatus::Denied &&
        controller.depots().at(fixture.source).reserved_out == 0 &&
        controller.depots().at(fixture.target).reserved_in == 0 &&
        controller.can_dispatch(fixture.ship), "R2 failure inside assignment leaves a terminal receipt without leases");
}


static void retained_request_retries_once() {
    using Access = sim::AgentAssignmentTestAccess;
    using graph_tests::expect;
    auto world = scenarios::make_lr5_simulation(42);
    sim::AgentSimulation controller(world, {24, true, true});
    const auto fixture = sim::create_strategy_scenario(world, controller);
    const auto order = controller.submit_delivery(fixture.ship, fixture.source, fixture.target, 1);
    Access::arm(controller, Access::Stage::Delivery);
    bool fired = false;
    try {
        controller.tick(world.tick());
    } catch (const std::bad_alloc&) {
        fired = true;
    }
    expect(fired && Access::at_front(controller, order) &&
        controller.delivery_order(order)->status == sim::DeliveryStatus::Queued,
        "R2 original request remains after actual injected preparation failure");
    world.step(sim::constants::fixed_time_step,{});
    controller.tick(world.tick());
    expect(!Access::at_front(controller, order) && controller.delivery_order(order)->status == sim::DeliveryStatus::Reserved &&
        controller.depots().at(fixture.source).reserved_out == 1 &&
        controller.depots().at(fixture.target).reserved_in == 1,
        "R2 original ID is processed once without duplicate reservation");
    controller.tick(world.tick());
    expect(controller.depots().at(fixture.source).reserved_out == 1 &&
        controller.depots().at(fixture.target).reserved_in == 1, "R2 same tick does not reserve again");
}

int main() {
    return graph_tests::run([] {
        using graph_tests::expect;
        using Access = sim::AgentAssignmentTestAccess;
        retained_request_retries_once();
        before_reservation(Access::Stage::Deadhead);
        before_reservation(Access::Stage::Delivery);
        assignment_rollback(Access::Stage::Assignment);
        assignment_rollback(Access::Stage::Roster);
        auto world = scenarios::make_lr5_simulation(871);
        sim::AgentSimulation controller(world, {24, true, true});
        const auto example = sim::create_strategy_scenario(world, controller);
        expect(!controller.inspect(example.ship), "T35 prior to assignment no agent");
        const auto id = controller.submit_delivery(example.ship, example.source, example.target, 1);
        Access::arm(controller, Access::Stage::Wake);
        bool threw = false;
        try {
            controller.tick(world.tick());
        } catch (const std::bad_alloc &) {
            threw = true;
        }
        expect(threw && !Access::armed, "T35 exception after real mission and roster insertion");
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
        Access::arm(controller, Access::Stage::Wake);
        try {
            controller.tick(world.tick());
        } catch (const std::bad_alloc &) {
        }
        expect(!Access::armed && controller.inspect(example.ship)->permit == prior &&
                   controller.delivery_order(reverse)->status == sim::DeliveryStatus::Denied &&
                   controller.delivery_order(retry)->status == sim::DeliveryStatus::Delivered &&
                   controller.depots().at(example.source).reserved_in == 0 &&
                   controller.depots().at(example.target).reserved_out == 0 &&
                   controller.depots().at(example.target).stock == 1 && controller.can_dispatch(example.ship),
               "T35 existing mission and scheduling stay intact when preparing its replacement fails");
    });
}
