#pragma once

namespace agents {

template <class Store>
std::size_t AgentRuntime<Store>::prospective_budget(const PlanningRetry& retry, std::uint64_t revision) const {
    if (retry.needs_plan || retry.revision != revision) {
        return limits.initial_attempt;
    }
    return retry.attempted >= limits.maximum_attempt / 2 ? limits.maximum_attempt : retry.attempted * 2;
}

template <class Store>
AgentRuntime<Store>::AgentRuntime(RuntimeLimits settings, Store storage) : roster(std::move(storage)), limits(settings) {
    if (limits.initial_attempt == 0 || limits.initial_attempt > limits.maximum_attempt ||
        limits.maximum_attempt > limits.per_tick || limits.critical_limit < limits.maximum_attempt || limits.critical_limit > limits.per_tick ||
        limits.per_tick - limits.critical_limit < limits.maximum_attempt) {
        throw std::invalid_argument("invalid agent budget");
    }
}

template <class Store>
AgentRoster<Store>& AgentRuntime<Store>::agents() noexcept {
    return roster;
}

template <class Store>
const AgentRoster<Store>& AgentRuntime<Store>::agents() const noexcept {
    return roster;
}

template <class Store>
bool AgentRuntime<Store>::confirm(std::uint32_t ship, std::uint64_t token, ActionOutcome outcome) {
    auto agent = roster.find(ship);
    return agent && agent->plan.confirm(token, outcome);
}

template <class Store>
void AgentRuntime<Store>::tick(std::uint64_t now, AgentDomain& domain,
    std::optional<std::span<const std::uint32_t>> selected) {
    if (previous_tick && now <= *previous_tick) {
        return;
    }
    if (selected && (!std::is_sorted(selected->begin(), selected->end()) ||
        std::adjacent_find(selected->begin(), selected->end()) != selected->end())) {
        throw std::invalid_argument("selected actor IDs must be unique and sorted");
    }
    previous_tick = now;
    const auto all = selected ? std::vector<std::uint32_t>{} : roster.ordered_ships();
    const auto candidates = selected.value_or(std::span<const std::uint32_t>(all));
    for (auto id : candidates) {
        auto record = roster.find(id);
        if (!record) continue;
        auto& agent = *record;
        if (agent.control.apply_tick_boundary()) {
            agent.plan.request_replan();
            agent.retry.needs_plan = true;
        }
    }
    domain.apply_events(now);
    std::map<std::uint32_t, Work> work;
    std::vector<PlanningRequest> requests;
    std::vector<std::uint32_t> eligible;
    for (auto id : candidates) {
        auto record = roster.find(id);
        if (!record) continue;
        auto& agent = *record;
        if (!domain.decision_due(agent, now)) continue;
        const auto observed = domain.observe(agent, now);
        if (!observed) {
            roster.erase(id);
            queued_since.erase(id);
            continue;
        }
        eligible.push_back(id);
        roster.enter_scene(id, observed->scene);
        if (agent.control.permit().owner != Controller::Agent) {
            queued_since.erase(id);
            continue;
        }
        auto input = domain.evaluate(agent, *observed);
        const auto goal = choose_goal(input.goals, input.minimum_level, agent.goal, 2);
        agent.goal_status = goal.status;
        if (agent.goal != goal.id) {
            agent.goal = goal.id;
            agent.plan.request_replan();
            agent.retry.needs_plan = true;
        }
        if (!goal.id) {
            queued_since.erase(id);
        }
        if (goal.id && (agent.plan.progress() == PlanProgress::Idle ||
            agent.plan.progress() == PlanProgress::Replan ||
            agent.plan.progress() == PlanProgress::Succeeded)) {
            const auto revision = input.revision;
            if (agent.retry.eligible(revision, prospective_budget(agent.retry, revision))) {
                const auto ready = queued_since.try_emplace(id, now).first;
                requests.push_back({id, input.minimum_level, ready->second});
                work.emplace(id, Work{id, *observed, std::move(input)});
            }
        }
    }

    std::size_t remaining = limits.per_tick;
    std::size_t used_critical = 0;
    const auto ordered = order_requests(std::move(requests), now, limits.starvation_age);
    const bool has_normal = std::any_of(ordered.begin(), ordered.end(), [](const auto& request) {
        return request.priority != NeedLevel::Critical;
    });
    for (const auto& request : ordered) {
        auto agent = *roster.find(request.ship);
        const auto& item = work.at(request.ship);
        const auto revision = item.inputs.revision;
        const auto allowance = request.priority == NeedLevel::Critical && has_normal
            ? std::min(remaining, limits.critical_limit - used_critical) : remaining;
        const auto budget = prospective_budget(agent.retry, revision);
        if (budget > allowance) {
            continue;
        }
        auto outcome = domain.plan(agent, item.observed, *agent.goal, budget);
        if (outcome.expanded > budget) {
            throw std::logic_error("planner exceeded agent expansion budget");
        }
        remaining -= outcome.expanded;
        if (request.priority == NeedLevel::Critical && has_normal) {
            used_critical += outcome.expanded;
        }
        queued_since.erase(request.ship);
        agent.last_plan_status = outcome.status;
        if (outcome.status == search::SearchStatus::Found) {
            agent.plan.replace(std::move(outcome.path));
            agent.retry.exhausted(revision, limits.maximum_attempt);
        } else {
            agent.retry.exhausted(revision, outcome.status == search::SearchStatus::BudgetExceeded
                ? budget : limits.maximum_attempt);
        }
    }

    domain.continue_accepted(remaining);
    for (auto id : eligible) {
        auto agent = *roster.find(id);
        const auto permit = agent.control.permit();
        if (permit.owner == Controller::Agent) {
            if (const auto issued = agent.plan.issue()) {
                if (const auto result = domain.execute({id, permit, *issued})) {
                    agent.plan.confirm(issued->token, *result);
                    if (*result == ActionOutcome::Rejected) {
                        agent.retry.needs_plan = false;
                    }
                }
            }
        }
    }
}

} // namespace agents
