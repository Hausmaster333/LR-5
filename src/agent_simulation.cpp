#include <sim/agent_simulation.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>
#include <utility>

namespace sim {
namespace {

constexpr std::uint64_t loaded = 1U;
constexpr std::uint64_t delivered = 2U;
constexpr std::uint64_t surveyed = 4U;
constexpr std::uint64_t serviced = 8U;
constexpr std::uint64_t docked = 16U;
constexpr std::uint32_t normal_goal = 1U;
constexpr std::uint32_t service_goal = 2U;
constexpr std::uint64_t status_period = 120U;
constexpr std::uint64_t status_lifetime = 3U * status_period;
constexpr double reserve_fuel = 30.0;

std::uint64_t whole(double value) {
    constexpr auto safe_maximum = static_cast<double>(std::numeric_limits<std::uint64_t>::max()) / 2.0;
    return static_cast<std::uint64_t>(std::clamp(std::isfinite(value) ? value : 0.0, 0.0, safe_maximum));
}

spatial::Point location(const Vec2& point) {
    return {point.x, point.y};
}

bool in_warp_space(const Spacecraft& ship) {
    return ship.warp_drive.state == WarpState::Transit;
}

}

bool AgentSimulation::assign(std::uint32_t ship, CivilianTask task, std::uint32_t beacon) {
    const auto* object = simulation.find_spacecraft(ship);
    auto unique = task.objectives;
    std::sort(unique.begin(), unique.end());
    if (!object || !object->alive() || !simulation.find_beacon(beacon) || task.objectives.empty() ||
        std::adjacent_find(unique.begin(), unique.end()) != unique.end() ||
        (task.role == agents::Role::Cargo && (task.objectives.size() != 1 || !simulation.find_beacon(task.pickup))) ||
        std::ranges::any_of(task.objectives, [&](auto id) { return !simulation.find_beacon(id); }) ||
        missions.contains(ship)) {
        return false;
    }
    Mission stored{};
    stored.task = std::move(task);
    stored.current_beacon = beacon;
    const auto role = stored.task.role;
    missions.emplace(ship, std::move(stored));
    try {
        if (!runtime.agents().add(ship, role, object->current_system_id)) {
            missions.erase(ship);
            return false;
        }
    } catch (...) {
        missions.erase(ship);
        throw;
    }
    return true;
}

bool AgentSimulation::add_service(CivilianService service) {
    if (!simulation.find_station(service.station) || !simulation.find_beacon(service.beacon) ||
        service_points.contains(service.station)) {
        return false;
    }
    service_points.emplace(service.station, service);
    try {
        services.try_emplace(service.station, service.fuel, service.repairs);
    } catch (...) {
        service_points.erase(service.station);
        throw;
    }
    return true;
}

bool AgentSimulation::set_service_enabled(std::uint32_t station, agents::ServiceKind kind, bool enabled) {
    const auto found = services.find(station);
    if (found == services.end()) return false;
    found->second.set_enabled(kind, enabled);
    return true;
}

void AgentSimulation::tick(std::uint64_t step) {
    runtime.tick(step, *this);
}

bool AgentSimulation::complete(std::uint32_t ship) const {
    const auto found = missions.find(ship);
    return found != missions.end() &&
        found->second.visited.size() == found->second.task.objectives.size();
}

std::vector<std::uint32_t> AgentSimulation::visited(std::uint32_t ship) const {
    const auto found = missions.find(ship);
    return found == missions.end() ? std::vector<std::uint32_t>{} : found->second.visited;
}

void AgentSimulation::apply_events(std::uint64_t tick) {
    now = tick;
    std::vector<agents::Contact> contacts;
    const auto add = [&](auto id, auto scene, auto point, auto kind) {
        if (spatial::valid(point)) {
            contacts.push_back({id, scene, point, kind});
        }
    };
    for (const auto& ship : simulation.spacecrafts()) {
        if (ship.alive() && !in_warp_space(ship)) {
            add(ship.id, ship.current_system_id, location(ship.body.position), agents::ContactKind::Ship);
        }
    }
    for (const auto& rock : simulation.asteroids()) {
        add(rock.id, rock.current_system_id, location(rock.body.position), agents::ContactKind::Asteroid);
    }
    for (const auto& station : simulation.stations()) {
        add(station.id, station.current_system_id, location(station.body.position), agents::ContactKind::Station);
    }
    frame.emplace(contacts);
    for (auto& [station, service] : services) {
        service.advance(now, [&](const agents::ServiceRequest& request) {
            const auto* ship = simulation.find_spacecraft(request.ship);
            return ship && ship->alive() &&
                ((ship->docking && ship->docking->station_id == station) ||
                 simulation.suitable_port_free(request.ship, station));
        });
    }
    for (auto& [ship, mission] : missions) {
        if (mission.pending) {
            apply_pending(ship, mission);
        } else if (mission.service_ticket) {
            const auto status = services.at(mission.reserved_station).result(mission.service_ticket);
            if (!status || (status->status != agents::ServiceStatus::Queued &&
                            status->status != agents::ServiceStatus::Reserved)) {
                mission.service_ticket = 0;
                mission.reserved_station = 0;
                ++mission.revision;
            }
        }
    }
}

std::optional<agents::OwnState> AgentSimulation::observe(agents::AgentRecord& agent, std::uint64_t tick) {
    const auto* ship = simulation.find_spacecraft(agent.ship);
    if (!ship || !ship->alive()) {
        missions.erase(agent.ship);
        return std::nullopt;
    }
    auto& mission = missions.at(agent.ship);
    const auto scene = in_warp_space(*ship) ? std::nullopt : std::optional{ship->current_system_id};
    if (scene && !mission.pending && !ship->warp_drive.active()) {
        std::optional<std::uint32_t> anchor;
        if (ship->docking) {
            const auto service = service_points.find(ship->docking->station_id);
            if (service != service_points.end()) anchor = service->second.beacon;
        } else if (const auto* system = simulation.find_star_system(*scene)) {
            double distance = std::numeric_limits<double>::infinity();
            for (const auto& beacon : system->navigation_beacons) {
                const auto delta = (beacon.body.position - ship->body.position).length();
                if (delta <= beacon.activation_radius &&
                    (delta < distance || (delta == distance && beacon.id < anchor.value_or(beacon.id)))) {
                    anchor = beacon.id;
                    distance = delta;
                }
            }
        }
        if (anchor && *anchor != mission.current_beacon) {
            mission.current_beacon = *anchor;
            ++mission.revision;
            agent.plan.request_replan();
        }
    }

    agents::OwnState own{ship->id, scene, location(ship->body.position),
        ship->fuel_mass, ship->warp_energy_j, ship->hit_points, !ship->engines.empty(), mission.task.id};
    auto next = spatial::valid(own.position) && frame ? frame->sense(own, ship->radar_range)
                                                     : std::vector<agents::Contact>{};
    if (!std::ranges::equal(next, mission.contacts, {}, &agents::Contact::id, &agents::Contact::id)) {
        ++mission.revision;
        if (mission.task.role == agents::Role::Scout) agent.plan.request_replan();
    }
    mission.contacts = std::move(next);

    const auto& graph = simulation.route_graph();
    for (const auto& edge : graph.edges()) {
        agent.navigation.publish_edge(edge.id);
        const auto* from = graph.find_node(edge.from_node_id);
        const auto* beacon = from ? simulation.find_beacon(from->beacon_id) : nullptr;
        const bool local = scene && beacon && mission.current_beacon == beacon->id
            && (ship->body.position - beacon->body.position).length() <= ship->radar_range;
        const bool subscribed = mission.pending && std::ranges::find(mission.pending->action.edges,
            edge.id.value) != mission.pending->action.edges.end();
        if (!local && !subscribed && tick % status_period != 0) continue;
        const auto status = edge.available ? agents::GateStatus::Open : agents::GateStatus::Closed;
        const auto prior = agent.navigation.known(edge.id, tick, status_lifetime);
        if (agent.navigation.observe(edge.id, {status, graph.revision(), tick}, tick) &&
            prior.last_status != status) {
            ++mission.revision;
        }
    }
    for (const auto& [id, service] : services) {
        const bool local = std::ranges::any_of(mission.contacts, [&](const auto& contact) {
            return contact.kind == agents::ContactKind::Station && contact.id == id;
        });
        const bool subscribed = mission.reserved_station == id;
        if (!local && !subscribed && tick % status_period != 0) continue;
        const std::pair live{service.service_available(agents::ServiceKind::Refuel),
                             service.service_available(agents::ServiceKind::Repair)};
        const auto prior = mission.known_services.find(id);
        if (prior == mission.known_services.end() || prior->second != live) {
            mission.known_services.insert_or_assign(id, live);
            ++mission.revision;
            if (!live.first || !live.second) agent.plan.request_replan();
        }
    }
    return own;
}

agents::PlanningInput AgentSimulation::evaluate(const agents::AgentRecord& agent,
                                                const agents::OwnState& observed) const {
    auto revision = missions.at(agent.ship).revision;
    const auto* ship = simulation.find_spacecraft(agent.ship);
    const bool critical = observed.fuel_kg < reserve_fuel || observed.integrity < ship->maximum_hit_points * 0.2;
    return {revision, critical ? agents::NeedLevel::Critical : agents::NeedLevel::Normal,
        {{normal_goal, agents::NeedLevel::Normal, 1, !complete(agent.ship)},
         {service_goal, agents::NeedLevel::Critical, 1, critical && !service_points.empty()}}};
}

RouteGraph AgentSimulation::knowledge_graph(const agents::AgentRecord& agent, bool reserve) const {
    auto snapshot = simulation.route_graph();
    for (const auto& edge : simulation.route_graph().edges()) {
        // Личный допуск проверяет исполнитель. Не копируем мировой флаг доступа в знания.
        snapshot.set_edge_status(edge.id,
            agent.navigation.route_use(edge.id, now, status_lifetime, reserve) != agents::RouteUse::Excluded, true);
    }
    return snapshot;
}

agents::PlannerOutcome AgentSimulation::plan(const agents::AgentRecord& agent,
    const agents::OwnState& observed, std::uint32_t goal, std::size_t limit) const {
    const auto& mission = missions.at(agent.ship);
    const auto* ship = simulation.find_spacecraft(agent.ship);
    const auto snapshot = knowledge_graph(agent, observed.fuel_kg > reserve_fuel);
    const bool repairing = observed.integrity < ship->maximum_hit_points * 0.2;
    const auto goal_fact = goal == service_goal ? serviced :
        mission.task.role == agents::Role::Cargo ? delivered : surveyed;
    auto candidates = [&](agents::PlanningState state) {
        using agents::ActionKind;
        std::vector<agents::PlanningTransition> result;
        const auto add = [&](agents::PlanningState next, ActionKind kind, auto id, std::uint64_t price) {
            result.push_back({next, {kind, static_cast<std::uint32_t>(id), 0}, price});
        };
        std::vector<std::uint32_t> targets;
        if (goal != service_goal && mission.task.role == agents::Role::Cargo) {
            if ((state.facts & loaded) == 0) targets.push_back(mission.task.pickup);
            else targets = mission.task.objectives;
        } else if (goal != service_goal) {
            for (auto point : mission.task.objectives) {
                if (std::ranges::find(mission.visited, point) != mission.visited.end()) continue;
                const auto* beacon = simulation.find_beacon(point);
                const auto blocked = beacon && std::ranges::any_of(mission.contacts, [&](const auto& contact) {
                    return contact.kind == agents::ContactKind::Asteroid &&
                        spatial::distance_squared(contact.position, location(beacon->body.position)) < 10000.0;
                });
                if (!blocked) targets.push_back(point);
            }
        }
        for (const auto& [id, service] : service_points) {
            const auto status = mission.known_services.find(id);
            const auto available = status == mission.known_services.end() ||
                (repairing ? status->second.second : status->second.first);
            if (available && (goal == service_goal || state.fuel < whole(ship->maximum_fuel_mass))) {
                targets.push_back(service.beacon);
            }
            if (state.location != service.beacon) continue;
            if (!(state.facts & docked) && available) {
                auto next = state;
                next.facts |= docked;
                next.service_station = id;
                result.push_back({next, {ActionKind::Dock, id, repairing ? 1U : 0U}, 1});
            } else if (state.service_station == id) {
                auto next = state;
                next.facts |= serviced;
                if (!repairing) next.fuel = whole(ship->maximum_fuel_mass);
                if (available) add(next, repairing ? ActionKind::Repair : ActionKind::Refuel, id, 2);
                next = state;
                next.facts &= ~docked;
                next.service_station = 0;
                add(next, ActionKind::Undock, id, 1);
            }
        }
        std::sort(targets.begin(), targets.end());
        targets.erase(std::unique(targets.begin(), targets.end()), targets.end());
        for (auto target : targets) {
            if (state.location == target) {
                if (goal == service_goal) continue;
                auto next = state;
                if (mission.task.role == agents::Role::Scout) {
                    next.facts |= surveyed;
                    add(next, ActionKind::Survey, target, 1);
                } else if ((state.facts & loaded) == 0) {
                    next.facts |= loaded;
                    add(next, ActionKind::Load, target, 1);
                } else {
                    next.facts |= delivered;
                    add(next, ActionKind::Deliver, target, 1);
                }
                continue;
            }
            if (state.facts & docked) continue;
            const auto paths = simulation.preview_known_routes_for_ship(agent.ship, state.location,
                target, snapshot, {static_cast<double>(state.fuel), static_cast<double>(state.energy)}, RouteCostMode::Fast);
            for (const auto& path : paths.routes) {
                auto next = state;
                next.location = target;
                agents::PlannedAction action{ActionKind::Travel, target, 0};
                bool payable = true;
                bool conditional = false;
                for (const auto& leg : path.legs) {
                    const auto fuel = whole(std::ceil(leg.quote.metrics.use.fuel_kg));
                    const auto energy = whole(std::ceil(leg.quote.metrics.use.energy_j));
                    if (next.fuel < fuel || next.energy < energy) { payable = false; break; }
                    next.fuel -= fuel;
                    next.energy -= energy;
                    conditional = conditional || agent.navigation.route_use(leg.edge, now, status_lifetime, true)
                        == agents::RouteUse::Conditional;
                    action.edges.push_back(leg.edge.value);
                }
                if (payable && (!conditional || next.fuel >= whole(reserve_fuel))) result.push_back({next, std::move(action), 1U + whole(path.total_cost)});
            }
        }
        return result;
    };
    const auto facts = (mission.loaded ? loaded : 0U) | (ship->docked() ? docked : 0U);
    agents::GoapProblem problem({mission.current_beacon, mission.task.id, facts,
        whole(observed.fuel_kg), whole(observed.energy_j),
        ship->docking ? ship->docking->station_id : 0U}, {goal_fact, 0}, candidates);
    search::SearchSolver<agents::PlannedAction, agents::GoapProblem::Cost> solver;
    auto result = solver.dijkstra(problem, {limit});
    return {result.status, std::move(result.path), result.metrics.expanded};
}

bool AgentSimulation::start_segment(std::uint32_t ship, Mission& mission) {
    auto& action = mission.pending->action;
    const auto* agent = runtime.agents().find(ship);
    const auto* object = simulation.find_spacecraft(ship);
    if (!object || !agent || agent->control.permit().owner != agents::Controller::Agent ||
        mission.next_leg >= action.edges.size()) return false;
    const auto* edge = simulation.route_graph().find_edge({action.edges[mission.next_leg]});
    const auto allowed = [&](const RouteEdge* candidate) {
        return candidate && agent->navigation.route_use(candidate->id, now, status_lifetime,
            object->fuel_mass > reserve_fuel) != agents::RouteUse::Excluded;
    };
    const auto route_has_new_denial = std::any_of(action.edges.begin() + mission.next_leg,
        action.edges.end(), [&](auto id) { return !allowed(simulation.route_graph().find_edge({id})); });
    if (route_has_new_denial) {
        const auto snapshot = knowledge_graph(*agent, object->fuel_mass > reserve_fuel);
        auto alternatives = simulation.preview_known_routes_for_ship(ship, mission.current_beacon,
            action.target, snapshot, {object->fuel_mass, object->warp_energy_j}, RouteCostMode::Fast);
        if (alternatives.routes.empty() || alternatives.routes.front().legs.empty()) return false;
        action.edges.clear();
        for (const auto& leg : alternatives.routes.front().legs) action.edges.push_back(leg.edge.value);
        mission.next_leg = 0;
        edge = simulation.route_graph().find_edge({action.edges.front()});
    }
    if (!allowed(edge)) return false;
    const auto* from = simulation.route_graph().find_node(edge->from_node_id);
    const auto* to = simulation.route_graph().find_node(edge->to_node_id);
    auto advisory = travel_link(*edge);
    advisory.open = true;
    advisory.allowed = true;
    const auto quote = travel::TravelModel::estimate(advisory, travel_profile(RouteCostMode::Fast));
    if (!from || !to || from->beacon_id != mission.current_beacon || !quote) return false;
    Route segment;
    segment.success = true;
    segment.cost_mode = RouteCostMode::Fast;
    segment.node_ids = {from->id, to->id};
    segment.beacon_ids = {from->beacon_id, to->beacon_id};
    segment.legs = {{edge->id, {from->id}, {to->id}, *quote}};
    segment.total_estimated_time = static_cast<double>(quote->metrics.duration) / travel::ticks_per_second;
    if (!simulation.start_warp_route_for_ship(ship, segment, false).success) return false;
    mission.leg_destination = to->beacon_id;
    return true;
}

bool AgentSimulation::request_service(const Spacecraft& ship, Mission& mission,
    std::uint32_t station, agents::ServiceKind kind) {
    auto entry = services.find(station);
    if (entry == services.end() || mission.service_ticket ||
        next_service_ticket == std::numeric_limits<std::uint64_t>::max()) return false;
    const auto is_fuel = kind == agents::ServiceKind::Refuel;
    const auto current = is_fuel ? ship.fuel_mass : ship.hit_points;
    const auto maximum = is_fuel ? ship.maximum_fuel_mass : ship.maximum_hit_points;
    const auto desired = whole(maximum - current);
    const auto safe = is_fuel ? reserve_fuel : maximum * 0.2;
    const auto minimum = std::max<std::uint64_t>(1, whole(std::ceil(safe - current)));
    if (!desired || desired < minimum) return false;
    const auto ticket = ++next_service_ticket;
    constexpr auto duration = 5U * status_period;
    const auto deadline = now > std::numeric_limits<std::uint64_t>::max() - duration
        ? std::numeric_limits<std::uint64_t>::max() : now + duration;
    if (!entry->second.enqueue({ticket, ship.id, kind, minimum, desired, deadline})) return false;
    mission.service_ticket = ticket;
    mission.reserved_station = station;
    return true;
}

bool AgentSimulation::request_control(std::uint32_t ship, agents::Controller owner) {
    auto* agent = runtime.agents().find(ship);
    if (!agent) return false;
    agent->control.request_handoff(owner);
    return true;
}

WarpCommandResult AgentSimulation::manual_travel(std::uint32_t ship, agents::ControlPermit permit,
    const Route& route) {
    const auto* agent = runtime.agents().find(ship);
    if (!agent || permit.owner != agents::Controller::Player || !agent->control.allows(permit)) {
        return {false, "Команда не от текущего владельца управления"};
    }
    return simulation.start_warp_route_for_ship(ship, route);
}

bool AgentSimulation::cancel_service(std::uint32_t ship) {
    const auto found = missions.find(ship);
    if (found == missions.end() || !found->second.service_ticket) return false;
    auto& mission = found->second;
    const auto success = services.at(mission.reserved_station).cancel(mission.service_ticket);
    if (success) {
        if (auto* object = simulation.find_spacecraft(ship)) object->docking_assist.reset();
        if (mission.pending) report(ship, mission, agents::ActionOutcome::Cancelled);
        mission.service_ticket = 0;
        mission.reserved_station = 0;
        ++mission.revision;
    }
    return success;
}

void AgentSimulation::report(std::uint32_t ship, Mission& mission, agents::ActionOutcome result) {
    if (!mission.pending) return;
    runtime.confirm(ship, mission.pending->token, result);
    const bool retain_ticket = mission.pending->action.kind == agents::ActionKind::Dock &&
        result == agents::ActionOutcome::Succeeded;
    mission.pending.reset();
    if (!retain_ticket && mission.service_ticket) {
        services.at(mission.reserved_station).cancel(mission.service_ticket);
        mission.service_ticket = 0;
        mission.reserved_station = 0;
    }
    mission.next_leg = 0;
    mission.leg_destination = 0;
    if (result == agents::ActionOutcome::Succeeded) ++mission.revision;
}

void AgentSimulation::apply_pending(std::uint32_t ship, Mission& mission) {
    using agents::ActionKind;
    using agents::ActionOutcome;
    auto* object = simulation.find_spacecraft(ship);
    const auto action = mission.pending->action.kind;
    const auto target = mission.pending->action.target;
    if (!object || !object->alive()) {
        if (const auto service = services.find(target); service != services.end() && mission.service_ticket) {
            service->second.cancel(mission.service_ticket);
        }
        report(ship, mission, ActionOutcome::Rejected);
        return;
    }
    switch (action) {
        case ActionKind::Travel:
            if (object->warp_drive.active()) return;
            if (object->warp_drive.issue != WarpIssue::None || !mission.leg_destination) {
                report(ship, mission, ActionOutcome::Rejected);
                return;
            }
            mission.current_beacon = mission.leg_destination;
            ++mission.next_leg;
            if (mission.current_beacon == target) report(ship, mission, ActionOutcome::Succeeded);
            else mission.leg_destination = 0;
            return;
        case ActionKind::Dock: {
            const auto outcome = services.at(target).result(mission.service_ticket);
            if (!outcome || outcome->status == agents::ServiceStatus::Unavailable ||
                outcome->status == agents::ServiceStatus::Cancelled) {
                object->docking_assist.reset();
                report(ship, mission, ActionOutcome::Rejected);
            } else if (object->docking && object->docking->station_id == target) {
                report(ship, mission, ActionOutcome::Succeeded);
            } else if (outcome->status == agents::ServiceStatus::Reserved && !object->docking_assist &&
                       simulation.suitable_port_free(ship, target)) {
                const auto attempt = simulation.try_toggle_docking_for_ship(ship, target);
                if (!attempt.success) report(ship, mission, ActionOutcome::Rejected);
                else if (object->docked()) report(ship, mission, ActionOutcome::Succeeded);
            }
            return;
        }
        case ActionKind::Refuel:
        case ActionKind::Repair: {
            auto& service = services.at(target);
            const auto outcome = service.result(mission.service_ticket);
            if (!outcome || outcome->status == agents::ServiceStatus::Unavailable ||
                outcome->status == agents::ServiceStatus::Cancelled) {
                report(ship, mission, ActionOutcome::Rejected);
                return;
            }
            if (outcome->status == agents::ServiceStatus::Reserved) {
                if (!object->docking || object->docking->station_id != target) {
                    service.cancel(mission.service_ticket);
                    report(ship, mission, ActionOutcome::Rejected);
                    return;
                }
                const auto amount = service.complete(mission.service_ticket, ship, now);
                if (!amount) {
                    report(ship, mission, ActionOutcome::Rejected);
                    return;
                }
                auto& quantity = action == ActionKind::Refuel ? object->fuel_mass : object->hit_points;
                const auto maximum = action == ActionKind::Refuel
                    ? object->maximum_fuel_mass : object->maximum_hit_points;
                quantity = std::min(maximum, quantity + static_cast<double>(*amount));
                report(ship, mission, ActionOutcome::Succeeded);
            }
            return;
        }
        default:
            report(ship, mission, ActionOutcome::Rejected);
    }
}

void AgentSimulation::continue_accepted() {
    for (auto& [ship, mission] : missions) {
        if (mission.pending && mission.pending->action.kind == agents::ActionKind::Travel &&
            !mission.leg_destination && !start_segment(ship, mission)) {
            report(ship, mission, agents::ActionOutcome::Rejected);
        }
    }
}

std::optional<agents::ActionOutcome> AgentSimulation::execute(const agents::AgentCommand& command) {
    using agents::ActionKind;
    using agents::ActionOutcome;
    const auto* agent = runtime.agents().find(command.ship);
    auto* ship = simulation.find_spacecraft(command.ship);
    if (!agent || !agent->control.allows(command.permit) || !ship || !ship->alive()) {
        return ActionOutcome::Rejected;
    }
    auto& mission = missions.at(command.ship);
    const auto& action = command.issued.action;
    if (mission.pending || ship->warp_drive.active()) return ActionOutcome::Rejected;
    switch (action.kind) {
        case ActionKind::Travel:
            mission.pending = command.issued;
            if (!start_segment(command.ship, mission)) {
                mission.pending.reset();
                return ActionOutcome::Rejected;
            }
            return std::nullopt;
        case ActionKind::Dock: {
            const auto point = service_points.find(action.target);
            const auto* station = simulation.find_station(action.target);
            const auto kind = action.variant ? agents::ServiceKind::Repair : agents::ServiceKind::Refuel;
            if (point == service_points.end() || !station || ship->docked() ||
                mission.current_beacon != point->second.beacon ||
                station->current_system_id != ship->current_system_id ||
                !simulation.suitable_port_exists(command.ship, action.target) ||
                (station->body.position - ship->body.position).length() > station->shield_radius + 250.0 ||
                !request_service(*ship, mission, action.target, kind)) return ActionOutcome::Rejected;
            mission.pending = command.issued;
            return std::nullopt;
        }
        case ActionKind::Undock:
            if (!ship->docked()) return ActionOutcome::Rejected;
            return simulation.try_toggle_docking_for_ship(command.ship, action.target).success
                ? ActionOutcome::Succeeded : ActionOutcome::Rejected;
        case ActionKind::Refuel:
        case ActionKind::Repair: {
            if (!ship->docking || ship->docking->station_id != action.target) return ActionOutcome::Rejected;
            const auto kind = action.kind == ActionKind::Refuel ? agents::ServiceKind::Refuel
                : agents::ServiceKind::Repair;
            if (mission.service_ticket ? mission.reserved_station != action.target
                : !request_service(*ship, mission, action.target, kind)) return ActionOutcome::Rejected;
            mission.pending = command.issued;
            return std::nullopt;
        }
        case ActionKind::Load:
            if (mission.task.role != agents::Role::Cargo || action.target != mission.task.pickup ||
                mission.current_beacon != action.target || mission.loaded) return ActionOutcome::Rejected;
            mission.loaded = true;
            ++mission.revision;
            return ActionOutcome::Succeeded;
        case ActionKind::Deliver:
        case ActionKind::Survey:
            if (mission.current_beacon != action.target ||
                (action.kind == ActionKind::Deliver && !mission.loaded) ||
                std::ranges::find(mission.task.objectives, action.target) == mission.task.objectives.end() ||
                std::ranges::find(mission.visited, action.target) != mission.visited.end()) {
                return ActionOutcome::Rejected;
            }
            mission.visited.push_back(action.target);
            if (action.kind == ActionKind::Deliver) mission.loaded = false;
            ++mission.revision;
            return ActionOutcome::Succeeded;
    }
    return ActionOutcome::Rejected;
}

}
