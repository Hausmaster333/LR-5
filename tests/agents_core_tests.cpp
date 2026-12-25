#include <type_traits>
#include <utility>
#include <agents/control.hpp>
#include <agents/decision.hpp>
#include <agents/execution.hpp>
#include <agents/goap.hpp>
#include <agents/knowledge.hpp>
#include <agents/station_service.hpp>
#include <agents/runtime.hpp>

#include <stdexcept>

namespace {

static_assert(!std::is_assignable_v<decltype((std::declval<const agents::AgentRoster<>&>()
    .find(0)->goal)), std::uint32_t>);
static_assert(std::is_assignable_v<decltype((std::declval<agents::AgentRoster<>&>()
    .find(0)->goal)), std::uint32_t>);

void require(bool condition) {
    if (!condition) {
        throw std::runtime_error("M5 core invariant failed");
    }
}

void navigation_knowledge() {
    agents::NavigationKnowledge first;
    agents::NavigationKnowledge second;
    const graph::EdgeId edge{1};
    first.publish_edge(edge);
    second.publish_edge(edge);
    require(first.observe(edge, {agents::GateStatus::Closed, 2, 10}, 10));
    require(!first.observe(edge, {agents::GateStatus::Open, 1, 7}, 11));
    require(first.route_use(edge, 11, 8, true) == agents::RouteUse::Excluded);
    require(second.route_use(edge, 11, 8, true) == agents::RouteUse::Conditional);
    require(second.route_use(edge, 11, 8, false) == agents::RouteUse::Excluded);
    require(second.observe(edge, {agents::GateStatus::Open, 1, 11}, 11));
    require(second.route_use(edge, 12, 8, false) == agents::RouteUse::Available);
    require(second.known(edge, 20, 8).freshness == agents::Freshness::Stale);
}

void controller_handoff() {
    agents::ControlOwnership control;
    const auto stale = control.permit();
    control.request_handoff(agents::Controller::Player);
    require(control.allows(stale));
    require(control.apply_tick_boundary());
    require(!control.allows(stale));
    control.request_handoff(agents::Controller::Agent);
    require(control.apply_tick_boundary());
    require(!control.allows(stale));
}

void resource_alternatives() {
    agents::GoapProblem problem({1, 1, 0, 100, 100}, {1, 0}, [](auto state) {
        using agents::ActionKind;
        using agents::PlanningTransition;
        if (state.location == 1) {
            return std::vector<PlanningTransition>{
                {{2, 1, 0, 90, 10}, {ActionKind::Travel, 2, 0}, 1},
                {{2, 1, 0, 50, 80}, {ActionKind::Travel, 2, 1}, 4}
            };
        }
        if (state.location == 2 && state.energy >= 20) {
            return std::vector<PlanningTransition>{
                {{3, 1, 1, state.fuel, state.energy - 20}, {ActionKind::Deliver, 3, 0}, 1}
            };
        }
        return std::vector<PlanningTransition>{};
    });
    search::SearchSolver<agents::PlannedAction, agents::GoapProblem::Cost> solver;
    require(solver.dijkstra(problem, {1}).status == search::SearchStatus::BudgetExceeded);
    const auto dijkstra = solver.dijkstra(problem);
    const auto astar = solver.a_star(problem, [](auto index) { return index == 0 ? 1U : 0U; });
    require(dijkstra.is_found() && astar.is_found());
    require(dijkstra.cost == 5 && astar.cost == dijkstra.cost);
    require(dijkstra.path.size() == 2 && dijkstra.path.front().variant == 1);
}

void decisions_and_execution() {
    using agents::GoalStatus;
    using agents::NeedLevel;
    const std::vector<agents::GoalCandidate> goals{
        {1, NeedLevel::Normal, 100, true}, {2, NeedLevel::Critical, 1, false}
    };
    require(agents::choose_goal(goals, NeedLevel::Critical, 1, 3).status == GoalStatus::SafeWait);
    require(agents::choose_goal(goals, NeedLevel::Normal, 1, 3).id == 1);
    agents::PlanningRetry retry;
    retry.exhausted(1, 10);
    require(!retry.eligible(1, 10) && retry.eligible(2, 10) && retry.eligible(1, 11));
    const auto queue = agents::order_requests({
        {1, NeedLevel::Normal, 1}, {2, NeedLevel::Service, 90}, {3, NeedLevel::Critical, 100}
    }, 100, 20);
    require(queue.at(0).ship == 3 && queue.at(1).ship == 1);

    agents::PlanExecution plan;
    require(plan.replace({{agents::ActionKind::Load, 1, 0}, {agents::ActionKind::Travel, 2, 0},
                          {agents::ActionKind::Deliver, 2, 0}}));
    const auto load = plan.issue();
    require(load && plan.confirm(load->token, agents::ActionOutcome::Succeeded));
    require(plan.steps().size() == 3 && plan.cursor() == 1 && plan.steps()[0].kind == agents::ActionKind::Load);
    const auto move = plan.issue();
    plan.request_replan();
    require(move && plan.steps().size() == 2 && plan.steps()[plan.cursor()].kind == agents::ActionKind::Travel);
    require(plan.confirm(move->token, agents::ActionOutcome::Cancelled) && plan.steps().empty());
    require(plan.replace({{agents::ActionKind::Travel, 1, 0}}));
    const auto issued = plan.issue();
    require(issued && !plan.issue());
    plan.request_replan();
    require(!plan.replace({}));
    require(plan.confirm(issued->token, agents::ActionOutcome::Succeeded));
    require(!plan.confirm(issued->token, agents::ActionOutcome::Succeeded));
    require(plan.progress() == agents::PlanProgress::Replan);
}

class FixtureDomain : public agents::AgentDomain {
    public:
        std::vector<std::uint32_t> log;

        void apply_events(std::uint64_t) override {
            log.push_back(1);
        }

        std::optional<agents::OwnState> observe(agents::AgentRecord& agent, std::uint64_t) override {
            log.push_back(2);
            return agents::OwnState{agent.ship, 42, {0, 0}, 100, 100, 1, true, 1};
        }

        agents::PlanningInput evaluate(const agents::AgentRead&, const agents::OwnState&) const override {
            return {1, agents::NeedLevel::Normal, {{1, agents::NeedLevel::Normal, 1, true}}};
        }

        agents::PlannerOutcome plan(const agents::AgentRead&, const agents::OwnState&,
                                    std::uint32_t, std::size_t) const override {
            return {search::SearchStatus::Found, {{agents::ActionKind::Survey, 2, 0}}, 1};
        }

        std::optional<agents::ActionOutcome> execute(const agents::AgentCommand&) override {
            log.push_back(3);
            return agents::ActionOutcome::Succeeded;
        }
};

void runtime_phases_and_membership() {
    agents::AgentRuntime runtime;
    FixtureDomain domain;
    require(runtime.agents().add(7, agents::Role::Cargo, 1));
    require(runtime.agents().add(8, agents::Role::Scout, 2));
    runtime.tick(1, domain);
    require(domain.log == std::vector<std::uint32_t>{1, 2, 2, 3, 3});
    require(runtime.agents().in_scene(42) == std::vector<std::uint32_t>{7, 8});
    require(runtime.agents().in_scene(1).empty());
    runtime.tick(1, domain);
    require(domain.log.size() == 5);
    runtime.agents().find(7)->control.request_handoff(agents::Controller::Player);
    runtime.tick(2, domain);
    require(domain.log == std::vector<std::uint32_t>{1, 2, 2, 3, 3, 1, 2, 2});
    require(runtime.agents().erase(7));
    require(runtime.agents().in_scene(42) == std::vector<std::uint32_t>{8});

    agents::ObservationFrame frame({
        {1, 1, {0, 0}, agents::ContactKind::Ship},
        {2, 1, {3, 4}, agents::ContactKind::Asteroid},
        {3, 2, {0, 0}, agents::ContactKind::Station}
    });
    agents::OwnState own{1, 1, {0, 0}, 2, 3, 1, true, 1};
    const auto contacts = frame.sense(own, 5);
    require(contacts.size() == 1 && contacts.front().id == 2);
    own.scene.reset();
    require(frame.sense(own, 5).empty());
}

void station_queue() {
    using agents::ServiceKind;
    using agents::ServiceStatus;
    agents::StationService station(80, 20);
    require(station.enqueue({1, 1, ServiceKind::Refuel, 60, 60, 100}));
    require(station.enqueue({2, 2, ServiceKind::Refuel, 30, 60, 100}));
    require(station.enqueue({3, 3, ServiceKind::Refuel, 10, 60, 100}));
    station.advance(1, [](const auto&) { return false; });
    require(!station.acknowledge(1));
    require(station.result(1)->status == ServiceStatus::Queued);
    require(!station.complete(1, 1, 1));
    station.advance(1);
    require(station.result(2)->status == ServiceStatus::Queued);
    require(!station.complete(1, 2, 2));
    require(station.complete(1, 1, 2) == 60);
    require(!station.complete(1, 1, 3));
    station.advance(3);
    require(station.result(2)->status == ServiceStatus::Unavailable);
    require(station.complete(3, 3, 4) == 20);
    require(station.enqueue({4, 1, ServiceKind::Repair, 10, 10, 5}));
    station.advance(4);
    station.advance(5);
    require(station.result(4)->status == ServiceStatus::Cancelled);
    require(station.acknowledge(4) && !station.result(4));
    require(station.enqueue({5, 2, ServiceKind::Repair, 20, 20, 100}));
    station.advance(6);
    require(station.complete(5, 2, 7) == 20);
}

}

int main() {
    navigation_knowledge();
    controller_handoff();
    resource_alternatives();
    decisions_and_execution();
    runtime_phases_and_membership();
    station_queue();
}
