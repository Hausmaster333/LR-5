#include <sim/agent_simulation.hpp>
#include <agents/approach.hpp>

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
constexpr std::uint32_t scout_goal_base = 100U;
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
    if (!object || !object->alive() || !simulation.find_beacon(beacon) || task.objectives.empty() || task.objectives.size() > 64 ||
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
    awaken(ship);
    return true;
}

void AgentSimulation::awaken(std::uint32_t ship) {
    if (!schedule.indexed_wake || !missions.contains(ship)) return;
    awake.insert(ship);
    if (const auto sleeping = sleeps.find(ship); sleeping != sleeps.end()) {
        waking.erase({sleeping->second, ship});
        sleeps.erase(sleeping);
    }
}

bool AgentSimulation::has_live_subscription(const Mission& mission) const {
    return mission.pending &&
        (mission.next_leg + 1 < mission.pending->action.route.size() ||
         std::ranges::any_of(service_points, [&](const auto& entry) {
             return entry.second.beacon == mission.pending->action.target;
         }));
}

void AgentSimulation::index_next(std::uint32_t id, SimTick tick) {
    if (!schedule.indexed_wake) return;
    const auto* agent = runtime.agents().find(id);
    const auto* ship = simulation.find_spacecraft(id);
    if (!agent || !ship) {
        awake.erase(id);
        return;
    }
    const auto& mission = missions.at(id);
    if (agent->control.permit().owner != agents::Controller::Agent || mission.service_ticket) return;
    // Подписки и действующий сервис пока остаются в консервативном фазовом режиме.
    const auto remainder = status_period - tick % status_period;
    if (tick > std::numeric_limits<SimTick>::max() - remainder) return;
    auto due = tick + remainder;
    if (in_warp_space(*ship) && schedule.transit_sleep && !has_live_subscription(mission)) {
        const auto arrival = ship->warp_drive.admitted_tick + ship->warp_drive.transit_ticks;
        if (arrival <= tick) return;
        due = std::min(due, arrival);
    } else if (simulation.coasting(id) && complete(id) && !mission.pending && schedule.aggregate_interval) {
        const auto interval = schedule.aggregate_interval;
        const auto phase = id % interval;
        const auto now_phase = tick % interval;
        const auto offset = phase > now_phase ? phase - now_phase : interval - (now_phase - phase);
        if (offset <= std::numeric_limits<SimTick>::max() - tick) due = std::min(due, tick + offset);
    } else return;
    waking.insert({due, id});
    sleeps.emplace(id, due);
    awake.erase(id);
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
    if (step < now || (stepped && step == now)) return;
    work_ids.clear();
    if (schedule.indexed_wake) {
        for (const auto id : simulation.coast_promotions()) awaken(id);
        while (!waking.empty() && waking.begin()->first <= step) {
            const auto id = waking.begin()->second;
            waking.erase(waking.begin());
            sleeps.erase(id);
            awaken(id);
        }
        work_ids.assign(awake.begin(), awake.end());
        schedule_stats.deferred += sleeps.size();
        schedule_stats.selected += work_ids.size();
        runtime.tick(step, *this, std::span<const std::uint32_t>(work_ids));
    } else {
        for (const auto& [id, mission] : missions) work_ids.push_back(id);
        schedule_stats.selected += work_ids.size();
        runtime.tick(step, *this);
    }
    stepped = true;
    for (auto& [ship, command] : player_commands) {
        const auto* agent = runtime.agents().find(ship);
        if (!agent || !agent->control.allows(command.permit) ||
            command.permit.owner != agents::Controller::Player) continue;
        if (command.travel) {
            const auto response = simulation.start_warp_route_for_ship(ship, *command.travel);
            missions.at(ship).refusal = response.issue;
        } else {
            const auto response = simulation.try_toggle_docking_for_ship(ship);
            if (!response.success) missions.at(ship).refusal = WarpIssue::ShipUnavailable;
        }
    }
    player_commands.clear();
    for (const auto ship : work_ids) {
        index_next(ship, step);
        const auto snapshot = inspection(ship);
        const auto prior = last_logged.find(ship);
        if (!snapshot || (prior != last_logged.end() && prior->second == *snapshot)) continue;
        last_logged.insert_or_assign(ship, *snapshot);
        journal.push_back({step, *snapshot});
        if (journal.size() > 2048) journal.pop_front();
    }
}

std::optional<CivilianInspection> AgentSimulation::inspection(std::uint32_t ship) {
    const auto* agent = runtime.agents().find(ship);
    if (!agent) return std::nullopt;
    const auto& mission = missions.at(ship);
    return CivilianInspection{ship, mission.task.role, mission.task.id, agent->goal,
        agent->control.permit().owner, agent->plan.progress(), agent->goal_status, agent->last_plan_status,
        mission.pending ? std::optional{mission.pending->action.kind} : std::nullopt,
        mission.contacts.size(), mission.visited.size(), mission.refusal};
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

CivilianDetail AgentSimulation::detail(std::uint32_t id) const {
    const auto* ship = simulation.find_spacecraft(id);
    const auto found = missions.find(id);
    if (!ship || !ship->alive() || found == missions.end()) return CivilianDetail::Detailed;
    const auto& mission = found->second;
    if (in_warp_space(*ship)) return CivilianDetail::EventDriven;
    const auto* agent = runtime.agents().find(id);
    if (!agent || agent->control.permit().owner == agents::Controller::Player) return CivilianDetail::Detailed;
    // Только пришвартованное тело с известной точной позой порта.
    // Близкий физический интерес, сервис и все текущие заявки остаются детальными.
    if ((ship->docked() || simulation.coasting(id)) && !ship->warp_drive.active() && !ship->docking_assist &&
        !mission.pending && !mission.service_ticket &&
        ship->current_system_id != simulation.active_star_system_id_value() &&
        ship->fuel_mass >= 2.0 * reserve_fuel && ship->hit_points >= ship->maximum_hit_points * 0.5) {
        return CivilianDetail::Aggregate;
    }
    return CivilianDetail::Detailed;
}

bool AgentSimulation::decision_due(const agents::AgentRecord& agent, std::uint64_t tick) {
    const auto level = detail(agent.ship);
    const auto player = agent.control.permit().owner == agents::Controller::Player;
    simulation.pin_coast_detail(agent.ship, player);
    const bool boundary = tick % status_period == 0;
    bool due = true;
    if (!player && level == CivilianDetail::Aggregate && schedule.aggregate_interval) {
        due = boundary || tick % schedule.aggregate_interval == agent.ship % schedule.aggregate_interval;
    } else if (!player && level == CivilianDetail::EventDriven && schedule.transit_sleep && !boundary) {
        const auto& mission = missions.at(agent.ship);
        const auto* record = simulation.find_spacecraft(agent.ship);
        const bool observation_changed = agent.scene.has_value() || !record || !record->alive();
        // Следующий сегмент и сервисная станция подписаны на срочные обновления.
        const bool has_continuation = has_live_subscription(mission);
        due = observation_changed || has_continuation;
    }
    if (const auto found = missions.find(agent.ship); found != missions.end()) {
        auto& mission = found->second;
        const auto epoch = agent.control.permit().epoch;
        if (mission.last_detail != level || mission.observed_controller_epoch != epoch) due = true;
        if (due) {
            mission.last_detail = level;
            mission.observed_controller_epoch = epoch;
        }
    }
    if (!due) ++schedule_stats.deferred;
    else if (level != CivilianDetail::Detailed) ++schedule_stats.aggregate;
    else ++schedule_stats.detailed;
    return due;
}

void AgentSimulation::build_observation_frame() {
    std::vector<agents::Contact> contacts;
    const auto add = [&](auto id, auto scene, auto point, auto kind) {
        if (spatial::valid(point)) contacts.push_back({id, scene, point, kind});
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
}

void AgentSimulation::apply_events(std::uint64_t tick) {
    now = tick;
    apply_strategy_commands();
    frame.reset();
    occupied_gates.clear();
    if (!work_ids.empty()) for (const auto& ship : simulation.spacecrafts()) {
        if (ship.warp_drive.reserved_gate) occupied_gates.insert(ship.warp_drive.reserved_gate);
    }
    // Отказ освобождает очередь и резерв до следующего распределения порта.
    for (const auto ship : work_ids) {
        auto& mission = missions.at(ship);
        if (mission.service_ticket && !simulation.station_access_for_ship(ship, mission.reserved_station)) {
            mission.known_services.insert_or_assign(mission.reserved_station, ServiceNotice{{false, false}, now});
            cancel_service(ship);
        }
    }
    for (auto& [station, service] : services) {
        service.advance(now, [&](const agents::ServiceRequest& request) {
            const auto* ship = simulation.find_spacecraft(request.ship);
            return ship && ship->alive() && simulation.station_access_for_ship(request.ship, station) &&
                ((ship->docking && ship->docking->station_id == station) ||
                 simulation.suitable_port_free(request.ship, station));
        });
    }
    for (const auto ship : work_ids) {
        auto& mission = missions.at(ship);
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
        cancel_service(agent.ship);
        if (const auto found = missions.find(agent.ship); found != missions.end() && found->second.delivery) {
            logistics.abort(*found->second.delivery, true);
        }
        simulation.pin_coast_detail(agent.ship, false);
        missions.erase(agent.ship);
        return std::nullopt;
    }
    auto& mission = missions.at(agent.ship);
    if (mission.delivery) {
        const auto& order = *logistics.get(*mission.delivery);
        const auto port = mission.loaded ? order.destination : order.source;
        const bool open = depot_available(agent.ship, port);
        if (order.status == DeliveryStatus::Reserved && (!open || !depot_available(agent.ship, order.destination))) {
            logistics.abort(order.id);
        }
        const bool available = open && order.status != DeliveryStatus::Cancelled;
        if (mission.logistics_access != available) {
            mission.logistics_access = available;
            ++mission.revision;
            agent.plan.request_replan();
            logistics.wait_reason(order.id, available ? "" : "Ожидание доступа к складу");
        }
    }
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
    if (scene && !frame) build_observation_frame();
    auto next = scene && spatial::valid(own.position) && frame ? frame->sense(own, ship->radar_range)
        : std::vector<agents::Contact>{};
    if (mission.task.role == agents::Role::Scout && scene) {
        std::vector<std::uint32_t> blocked;
        for (auto point : mission.task.objectives) {
            const auto* beacon = simulation.find_beacon(point);
            const auto* system = simulation.find_star_system_for_beacon(point);
            if (!beacon || !system || system->id != *scene) continue;
            const auto near_objective = [&](const agents::Contact& contact) {
                return contact.kind == agents::ContactKind::Asteroid &&
                    spatial::distance_squared(contact.position, location(beacon->body.position)) < 10000.0;
            };
            if (std::ranges::any_of(next, near_objective)) blocked.push_back(point);
        }
        // Тот же контакт может заблокировать точку, не меняя свой ID.
        if (blocked != mission.blocked_objectives) {
            mission.blocked_objectives = std::move(blocked);
            ++mission.revision;
            agent.plan.request_replan();
        }
    }
    mission.contacts = std::move(next);

    const auto expired = std::erase_if(mission.denied_access, [&](const auto& refusal) {
        return tick - refusal.second > status_lifetime;
    });
    if (expired) ++mission.revision;
    const auto& graph = simulation.route_graph();
    for (const auto& edge : graph.edges()) {
        agent.navigation.publish_edge(edge.id);
        const auto* from = graph.find_node(edge.from_node_id);
        const auto* beacon = from ? simulation.find_beacon(from->beacon_id) : nullptr;
        const bool local = scene && beacon && mission.current_beacon == beacon->id
            && (ship->body.position - beacon->body.position).length() <= ship->radar_range;
        const agents::NavigationStep* remaining = nullptr;
        if (mission.pending) {
            const auto& route = mission.pending->action.route;
            const auto first = mission.next_leg + (in_warp_space(*ship) ? 1 : 0);
            for (std::size_t i = first; i < route.size(); ++i)
                if (route[i].edge == edge.id) { remaining = &route[i]; break; }
        }
        if (!local && !remaining && tick % status_period != 0) continue;
        const std::pair policy{simulation.edge_access_for_ship(agent.ship, edge),
                               simulation.edge_risk_for_ship(agent.ship, edge)};
        const auto previous = mission.known_edge_policy.find(edge.id.value);
        if (previous == mission.known_edge_policy.end() || previous->second != policy) {
            if (remaining && policy.first && std::abs(remaining->quote.metrics.hazard - policy.second) >= 0.01)
                mission.route_cost_changed = true;
            mission.known_edge_policy.insert_or_assign(edge.id.value, policy);
            if (policy.first) mission.denied_access.erase(edge.id.value);
            ++mission.revision;
        }
        const auto status = !edge.available ? agents::GateStatus::Closed :
            occupied_gates.contains(edge.gate_id) ? agents::GateStatus::Busy : agents::GateStatus::Open;
        const auto prior = agent.navigation.known(edge.id, tick, status_lifetime);
        const auto prohibited = [](auto fact) { return fact == agents::GateStatus::Closed; };
        if (agent.navigation.observe(edge.id, {status, tick, tick}, tick) &&
            (prohibited(prior.last_status) != prohibited(status) ||
                prior.freshness != agents::Freshness::Current)) ++mission.revision;
    }
    for (const auto& [id, service] : services) {
        const bool local = std::ranges::any_of(mission.contacts, [&](const auto& contact) {
            return contact.kind == agents::ContactKind::Station && contact.id == id;
        });
        const bool subscribed = mission.reserved_station == id ||
            (mission.pending && mission.pending->action.kind == agents::ActionKind::Travel &&
             mission.pending->action.target == service_points.at(id).beacon);
        if (!local && !subscribed && tick % status_period != 0) continue;
        const bool allowed = simulation.station_access_for_ship(agent.ship, id);
        const std::pair live{allowed && service.service_available(agents::ServiceKind::Refuel),
                             allowed && service.service_available(agents::ServiceKind::Repair)};
        const auto prior = mission.known_services.find(id);
        const bool repairing = ship->hit_points < ship->maximum_hit_points * 0.5;
        const bool lost_current_service = prior != mission.known_services.end() &&
            (repairing ? prior->second.available.second && !live.second :
                         prior->second.available.first && !live.first);
        const bool changed = prior == mission.known_services.end() || prior->second.available != live;
        mission.known_services.insert_or_assign(id, ServiceNotice{live, tick});
        if (changed) {
            ++mission.revision;
            if (subscribed && lost_current_service && mission.pending &&
                mission.pending->action.kind == agents::ActionKind::Travel) agent.plan.request_replan();
        }
    }
    return own;
}

agents::PlanningInput AgentSimulation::evaluate(const agents::AgentRecord& agent,
                                                const agents::OwnState& observed) const {
    const auto& mission = missions.at(agent.ship);
    const auto* ship = simulation.find_spacecraft(agent.ship);
    const bool critical = observed.fuel_kg < reserve_fuel || observed.integrity < ship->maximum_hit_points * 0.2;
    const bool maintenance = observed.fuel_kg < 2.0 * reserve_fuel ||
        observed.integrity < ship->maximum_hit_points * 0.5;
    agents::PlanningInput result{mission.revision,
        critical ? agents::NeedLevel::Critical : agents::NeedLevel::Normal, {}};
    if (mission.task.role == agents::Role::Cargo) {
        result.goals.push_back({normal_goal, agents::NeedLevel::Normal, 20, !complete(agent.ship) && mission.logistics_access.value_or(true)});
    } else {
        for (std::size_t i = 0; i < mission.task.objectives.size(); ++i) {
            const auto point = mission.task.objectives[i];
            const bool available = std::ranges::find(mission.visited, point) == mission.visited.end() &&
                std::ranges::find(mission.blocked_objectives, point) == mission.blocked_objectives.end();
            const auto utility = point == mission.current_beacon ? 30 : 20 - static_cast<int>(i);
            result.goals.push_back({scout_goal_base + static_cast<std::uint32_t>(i),
                agents::NeedLevel::Normal, utility, available});
        }
    }
    const bool need_repair = observed.integrity < ship->maximum_hit_points * 0.5;
    const bool service_known_possible = std::ranges::any_of(service_points, [&](const auto& entry) {
        const auto status = mission.known_services.find(entry.first);
        return status == mission.known_services.end() || now - status->second.observed_at > status_lifetime ||
            (need_repair ? status->second.available.second : status->second.available.first);
    });
    result.goals.push_back({service_goal,
        critical ? agents::NeedLevel::Critical : agents::NeedLevel::Normal,
        critical ? 100 : 25, (critical || maintenance) && service_known_possible});
    return result;
}

RouteGraph AgentSimulation::knowledge_graph(const agents::AgentRecord& agent, bool reserve) const {
    auto snapshot = simulation.route_graph();
    for (const auto& edge : simulation.route_graph().edges()) {
        const auto& policies = missions.at(agent.ship).known_edge_policy;
        const auto policy = policies.find(edge.id.value);
        const bool allowed = policy == policies.end() ? reserve : policy->second.first;
        snapshot.set_edge_snapshot(edge.id,
            agent.navigation.route_use(edge.id, now, status_lifetime, reserve) != agents::RouteUse::Excluded &&
            !missions.at(agent.ship).denied_access.contains(edge.id.value), allowed,
            policy == policies.end() ? 0.0 : policy->second.second);
    }
    return snapshot;
}

agents::PlannerOutcome AgentSimulation::plan(const agents::AgentRecord& agent,
    const agents::OwnState& observed, std::uint32_t goal, std::size_t limit) const {
    const auto& mission = missions.at(agent.ship);
    const auto* ship = simulation.find_spacecraft(agent.ship);
    const auto snapshot = knowledge_graph(agent, observed.fuel_kg > reserve_fuel);
    const bool repairing = observed.integrity < ship->maximum_hit_points * 0.5;
    const auto goal_fact = goal == service_goal ? serviced :
        mission.task.role == agents::Role::Cargo ? delivered : surveyed;
    struct Budget {
        std::size_t remaining;
        bool cut{};
    } budget{limit};
    struct Exhausted {};
    const auto charge = [&](const RoutePreviewResult& preview) {
        if (preview.expanded > budget.remaining) throw std::logic_error("nested navigation exceeded budget");
        budget.remaining -= preview.expanded;
        budget.cut = budget.cut || preview.search_status == search::SearchStatus::BudgetExceeded;
    };
    const search::SearchObserver<std::uint64_t> observer{&budget, [](void* context, const auto& event) {
        if (event.kind != search::SearchEventKind::Expanded) return;
        auto& ledger = *static_cast<Budget*>(context);
        if (!ledger.remaining) throw Exhausted{};
        --ledger.remaining;
    }};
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
        } else if (goal >= scout_goal_base) {
            const auto index = goal - scout_goal_base;
            if (index < mission.task.objectives.size()) targets.push_back(mission.task.objectives[index]);
        }
        for (const auto& [id, service] : service_points) {
            const auto status = mission.known_services.find(id);
            const auto available = status == mission.known_services.end() ||
                now - status->second.observed_at > status_lifetime ||
                (repairing ? status->second.available.second : status->second.available.first);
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
            const travel::Resources resources{static_cast<double>(state.fuel), static_cast<double>(state.energy)};
            RoutePreviewResult paths;
            // Утверждённое иерархическое предложение — только подсказка. Каждый EdgeId
            // заново проверяется по знанию агента и входит в общий бюджет GOAP.
            const auto* hint = mission.strategy_route ? &*mission.strategy_route : nullptr;
            if (hint && hint->beacon_ids.front() == state.location && hint->beacon_ids.back() == target &&
                hint->legs.size() <= budget.remaining) {
                Route validated = *hint;
                validated.total_cost = 0;
                auto fuel_left = state.fuel;
                auto energy_left = state.energy;
                bool conditional = false;
                bool valid = true;
                for (auto& leg : validated.legs) {
                    --budget.remaining;
                    const auto* edge = snapshot.find_edge(leg.edge);
                    if (!edge || edge->from_node_id != leg.from.value || edge->to_node_id != leg.to.value) {
                        valid = false;
                        break;
                    }
                    const auto quote = travel::TravelModel::estimate(travel_link(*edge),
                        travel_profile(RouteCostMode::EarliestArrival));
                    if (!quote) { valid = false; break; }
                    leg.quote = *quote;
                    validated.total_cost += quote->cost;
                    const auto fuel = whole(std::ceil(quote->metrics.use.fuel_kg));
                    const auto energy = whole(std::ceil(quote->metrics.use.energy_j));
                    if (fuel > fuel_left || energy > energy_left) { valid = false; break; }
                    fuel_left -= fuel;
                    energy_left -= energy;
                    conditional = conditional || agent.navigation.route_use(leg.edge, now, status_lifetime, true) ==
                        agents::RouteUse::Conditional;
                }
                if (valid && (!conditional || fuel_left >= whole(reserve_fuel)))
                    paths.routes.push_back(std::move(validated));
            }
            if (paths.routes.empty()) {
                paths = simulation.preview_known_routes_for_ship(agent.ship, state.location,
                    target, snapshot, resources,
                    mission.delivery ? RouteCostMode::EarliestArrival : RouteCostMode::Fast,
                    {mission.task.free_warp ? budget.remaining / 2 : budget.remaining});
                charge(paths);
            }
            if (mission.task.free_warp && !budget.remaining) budget.cut = true;
            if (mission.task.free_warp && budget.remaining) {
                auto hybrid = simulation.preview_known_hybrid_for_ship(agent.ship, state.location,
                    target, snapshot, resources, *mission.task.free_warp, {budget.remaining});
                charge(hybrid);
                for (auto& path : hybrid.routes) {
                    if (std::ranges::any_of(path.implicit_legs, [](const auto& leg) { return leg.has_value(); })) {
                        paths.routes.push_back(std::move(path));
                    }
                }
            }
            for (const auto& path : paths.routes) {
                auto next = state;
                next.location = target;
                agents::PlannedAction action{ActionKind::Travel, target, 0};
                bool payable = true;
                bool conditional = false;
                for (std::size_t index = 0; index < path.legs.size(); ++index) {
                    const auto& leg = path.legs[index];
                    const auto* implicit = path.implicit_at(index);
                    const auto fuel = whole(std::ceil(leg.quote.metrics.use.fuel_kg));
                    const auto energy = whole(std::ceil(leg.quote.metrics.use.energy_j));
                    if (next.fuel < fuel || next.energy < energy) { payable = false; break; }
                    next.fuel -= fuel;
                    next.energy -= energy;
                    conditional = conditional || (!implicit &&
                        agent.navigation.route_use(leg.edge, now, status_lifetime, true) ==
                            agents::RouteUse::Conditional);
                    action.route.push_back({path.beacon_ids[index], path.beacon_ids[index + 1],
                        implicit ? std::nullopt : std::optional{leg.edge},
                        implicit ? std::optional{*implicit} : std::nullopt, leg.quote});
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
    try {
        auto result = mission.task.use_a_star
            ? solver.a_star(problem, [&](auto index) { return problem.is_goal(index) ? 0U : 1U; },
                            {limit}, observer)
            : solver.dijkstra(problem, {limit}, observer);
        if (!result.is_found() && budget.cut) result.status = search::SearchStatus::BudgetExceeded;
        return {result.status, std::move(result.path), limit - budget.remaining};
    } catch (const Exhausted&) {
        return {search::SearchStatus::BudgetExceeded, {}, limit - budget.remaining};
    }
}

void AgentSimulation::learn_refusal(std::uint32_t ship, Mission& mission, WarpIssue issue) {
    mission.refusal = issue;
    if (!mission.pending || mission.next_leg >= mission.pending->action.route.size()) return;
    const auto& segment = mission.pending->action.route[mission.next_leg];
    if (!segment.edge) return;
    if (issue == WarpIssue::GateClosed) {
        auto* agent = runtime.agents().find(ship);
        if (agent && agent->navigation.observe(*segment.edge,
                {agents::GateStatus::Closed, now, now}, now)) ++mission.revision;
    } else if (issue == WarpIssue::AccessDenied) {
        if (mission.denied_access.try_emplace(segment.edge->value, now).second) ++mission.revision;
    }
}

bool AgentSimulation::start_segment(std::uint32_t ship, Mission& mission, std::size_t& budget) {
    auto& action = mission.pending->action;
    auto* agent = runtime.agents().find(ship);
    const auto* object = simulation.find_spacecraft(ship);
    if (!object || !agent || agent->control.permit().owner != agents::Controller::Agent ||
        mission.next_leg >= action.route.size()) return false;
    const auto allowed = [&](const agents::NavigationStep& candidate) {
        if (!candidate.edge) return true;
        const auto policy = mission.known_edge_policy.find(candidate.edge->value);
        return (policy == mission.known_edge_policy.end() || policy->second.first) &&
            (!mission.denied_access.contains(candidate.edge->value) &&
            agent->navigation.route_use(*candidate.edge, now, status_lifetime,
            object->fuel_mass > reserve_fuel) != agents::RouteUse::Excluded);
    };
    mission.deferred_navigation = false;
    const bool feasible = std::all_of(action.route.begin() + mission.next_leg, action.route.end(), allowed);
    const bool may_attempt = budget && (!mission.route_repair_attempt ||
        mission.route_repair_attempt->second != mission.revision ||
        mission.route_repair_attempt->first < budget);
    if (!feasible || (mission.route_cost_changed && may_attempt)) {
        if (!may_attempt) {
            mission.deferred_navigation = true;
            agent->last_plan_status = search::SearchStatus::BudgetExceeded;
            return true;
        }
        const auto attempt = budget;
        const auto snapshot = knowledge_graph(*agent, object->fuel_mass > reserve_fuel);
        const travel::Resources resources{object->fuel_mass, object->warp_energy_j};
        auto alternatives = simulation.preview_known_routes_for_ship(ship, mission.current_beacon,
            action.target, snapshot, resources,
            mission.delivery ? RouteCostMode::EarliestArrival : RouteCostMode::Fast,
            {mission.task.free_warp ? budget / 2 : budget});
        if (alternatives.expanded > budget) throw std::logic_error("route repair exceeded budget");
        budget -= alternatives.expanded;
        auto limited = alternatives.search_status == search::SearchStatus::BudgetExceeded;
        if (alternatives.routes.empty() && mission.task.free_warp && budget) {
            alternatives = simulation.preview_known_hybrid_for_ship(ship, mission.current_beacon,
                action.target, snapshot, resources, *mission.task.free_warp, {budget});
            if (alternatives.expanded > budget) throw std::logic_error("mixed route repair exceeded budget");
            budget -= alternatives.expanded;
            limited = limited || alternatives.search_status == search::SearchStatus::BudgetExceeded;
        }
        if (alternatives.routes.empty() || alternatives.routes.front().legs.empty()) {
            if (limited && !feasible) {
                mission.route_repair_attempt = {attempt, mission.revision};
                mission.deferred_navigation = true;
                agent->last_plan_status = search::SearchStatus::BudgetExceeded;
                return true;
            }
            if (!feasible) return false;
        } else {
            const auto& path = alternatives.routes.front();
            action.route.clear();
            for (std::size_t index = 0; index < path.legs.size(); ++index) {
                const auto& leg = path.legs[index];
                const auto* implicit = path.implicit_at(index);
                action.route.push_back({path.beacon_ids[index], path.beacon_ids[index + 1],
                    implicit ? std::nullopt : std::optional{leg.edge},
                    implicit ? std::optional{*implicit} : std::nullopt, leg.quote});
            }
            mission.next_leg = 0;
        }
        mission.route_cost_changed = false;
        mission.route_repair_attempt.reset();
    }
    const auto& selected = action.route[mission.next_leg];
    const auto* from = simulation.route_graph().find_node_by_beacon(selected.from);
    const auto* to = simulation.route_graph().find_node_by_beacon(selected.to);
    const auto* beacon = simulation.find_beacon(selected.from);
    const auto* scene = simulation.find_star_system_for_beacon(selected.from);
    if (!from || !to || !beacon || !scene || selected.from != mission.current_beacon || !allowed(selected)) return false;
    const auto offset = beacon->body.position - object->body.position;
    const auto relative_velocity = object->body.velocity - beacon->body.velocity;
    const auto distance = offset.length();
    const auto relative_speed = relative_velocity.length();
    constexpr double arrival_speed = 5.0;
    if (distance > beacon->activation_radius || relative_speed > arrival_speed || mission.approach_started) {
        if (!mission.approach_started) {
            mission.approach_started = now;
            mission.best_approach = distance;
            mission.best_approach_speed = relative_speed;
            mission.last_progress = now;
        }
        if (distance <= beacon->activation_radius && relative_speed + 0.25 < mission.best_approach_speed) {
            mission.best_approach_speed = relative_speed;
            mission.last_progress = now;
        }
        if (distance + 0.25 < mission.best_approach) {
            mission.best_approach = distance;
            mission.last_progress = now;
        }
        const agents::ApproachLimits limits{beacon->activation_radius, beacon->activation_radius + 2000.0,
            35, 3, arrival_speed, reserve_fuel, 120 * 180, 120 * 15};
        const auto decision = agents::civilian_approach({{offset.x, offset.y},
            {relative_velocity.x, relative_velocity.y}, object->fuel_mass,
            now - *mission.approach_started, now - mission.last_progress, true,
            scene->id == object->current_system_id}, limits);
        if (decision.status == agents::ApproachStatus::Rejected) return false;
        if (decision.status == agents::ApproachStatus::Steering)
            return simulation.queue_civilian_acceleration(ship, {decision.acceleration.x, decision.acceleration.y}, reserve_fuel);
        mission.approach_started.reset();
    }
    Route segment;
    segment.success = true;
    segment.cost_mode = selected.free ? RouteCostMode::Balanced :
        mission.delivery ? RouteCostMode::EarliestArrival : RouteCostMode::Fast;
    segment.node_ids = {from->id, to->id};
    segment.beacon_ids = {selected.from, selected.to};
    segment.legs = {{selected.edge.value_or(graph::EdgeId{std::numeric_limits<std::uint32_t>::max()}),
        {from->id}, {to->id}, selected.quote}};
    if (selected.free) {
        segment.hybrid_profile = mission.task.free_warp;
        segment.implicit_legs = {selected.free};
    }
    segment.total_estimated_time = static_cast<double>(selected.quote.metrics.duration) / travel::ticks_per_second;
    const auto start = simulation.start_warp_route_for_ship(ship, segment, false);
    if (!start.success) {
        learn_refusal(ship, mission, start.issue);
        return false;
    }
    mission.refusal = WarpIssue::None;
    mission.leg_destination = selected.to;
    return true;
}

bool AgentSimulation::request_service(const Spacecraft& ship, Mission& mission,
    std::uint32_t station, agents::ServiceKind kind) {
    auto entry = services.find(station);
    if (entry == services.end() || mission.service_ticket ||
        next_service_ticket == std::numeric_limits<std::uint64_t>::max()) return false;
    if (!simulation.station_access_for_ship(ship.id, station)) {
        const auto seen = mission.known_services.find(station);
        if (seen == mission.known_services.end() || seen->second.available != std::pair{false, false}) {
            mission.known_services.insert_or_assign(station, ServiceNotice{{false, false}, now});
            ++mission.revision;
        }
        return false;
    }
    const auto is_fuel = kind == agents::ServiceKind::Refuel;
    const auto current = is_fuel ? ship.fuel_mass : ship.hit_points;
    const auto maximum = is_fuel ? ship.maximum_fuel_mass : ship.maximum_hit_points;
    const auto desired = whole(maximum - current);
    const auto safe = is_fuel ? reserve_fuel : maximum * 0.2;
    const auto minimum = std::max<std::uint64_t>(1, whole(std::ceil(safe - current)));
    if (!desired || desired < minimum) return false;
    const auto ticket = ++next_service_ticket;
    constexpr auto duration = 120U * status_period;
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
    awaken(ship);
    return true;
}

WarpCommandResult AgentSimulation::manual_travel(std::uint32_t ship, agents::ControlPermit permit,
    const Route& route) {
    const auto* agent = runtime.agents().find(ship);
    if (!agent || permit.owner != agents::Controller::Player || !agent->control.allows(permit)) {
        return {false, "Команда не от текущего владельца управления"};
    }
    player_commands.insert_or_assign(ship, PlayerCommand{permit, route});
    return {true, {}};
}

bool AgentSimulation::manual_docking(std::uint32_t ship, agents::ControlPermit permit) {
    const auto* agent = runtime.agents().find(ship);
    if (!agent || !agent->control.allows(permit) || permit.owner != agents::Controller::Player) return false;
    player_commands.insert_or_assign(ship, PlayerCommand{permit, std::nullopt});
    return true;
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
    mission.approach_started.reset();
    mission.deferred_navigation = false;
    mission.route_cost_changed = false;
    mission.route_repair_attempt.reset();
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
            if (object->warp_drive.active() || mission.approach_started || mission.deferred_navigation) return;
            if (object->warp_drive.issue != WarpIssue::None || !mission.leg_destination) {
                learn_refusal(ship, mission, object->warp_drive.issue);
                report(ship, mission, ActionOutcome::Rejected);
                return;
            }
            mission.current_beacon = mission.leg_destination;
            ++mission.next_leg;
            if (mission.current_beacon == target) {
                report(ship, mission, ActionOutcome::Succeeded);
            } else if (const auto* agent = runtime.agents().find(ship); agent && agent->plan.replan_requested()) {
                // Уже завершённый сегмент сохраняем; следующий становится новым решением.
                report(ship, mission, ActionOutcome::Rejected);
            } else {
                mission.leg_destination = 0;
            }
            return;
        case ActionKind::Dock: {
            if (!simulation.station_access_for_ship(ship, target) &&
                (!object->docking || object->docking->station_id != target)) {
                services.at(target).cancel(mission.service_ticket);
                object->docking_assist.reset();
                report(ship, mission, ActionOutcome::Rejected);
                return;
            }
            const auto outcome = services.at(target).result(mission.service_ticket);
            if (!outcome || outcome->status == agents::ServiceStatus::Unavailable ||
                outcome->status == agents::ServiceStatus::Cancelled) {
                object->docking_assist.reset();
                report(ship, mission, ActionOutcome::Rejected);
            } else if (object->docking && object->docking->station_id == target) {
                report(ship, mission, ActionOutcome::Succeeded);
            } else if (outcome->status == agents::ServiceStatus::Reserved && !object->docking_assist &&
                       simulation.suitable_port_free(ship, target)) {
                const auto attempt = simulation.try_toggle_docking_for_ship(ship, target, true);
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
                if (!simulation.station_access_for_ship(ship, target) || !object->docking || object->docking->station_id != target) {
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
                if (quantity < maximum) {
                    if (auto* agent = runtime.agents().find(ship)) agent->plan.request_replan();
                }
                report(ship, mission, ActionOutcome::Succeeded);
            }
            return;
        }
        default:
            report(ship, mission, ActionOutcome::Rejected);
    }
}

void AgentSimulation::continue_accepted(std::size_t& remaining) {
    for (const auto ship : work_ids) {
        const auto found = missions.find(ship);
        if (found == missions.end()) continue;
        auto& mission = found->second;
        if (mission.pending && mission.pending->action.kind == agents::ActionKind::Travel &&
            !mission.leg_destination && !start_segment(ship, mission, remaining)) {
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
        case ActionKind::Travel: {
            mission.pending = command.issued;
            std::size_t no_new_search = 0;
            if (!start_segment(command.ship, mission, no_new_search)) {
                mission.pending.reset();
                mission.approach_started.reset();
                return ActionOutcome::Rejected;
            }
            return std::nullopt;
        }
        case ActionKind::Dock: {
            const auto point = service_points.find(action.target);
            const auto* station = simulation.find_station(action.target);
            const auto kind = action.variant ? agents::ServiceKind::Repair : agents::ServiceKind::Refuel;
            if (point == service_points.end() || !station || ship->docked() ||
                mission.current_beacon != point->second.beacon ||
                station->current_system_id != ship->current_system_id ||
                !simulation.suitable_port_exists(command.ship, action.target) ||
                (station->body.position - ship->body.position).length() > station->shield_radius + 1200.0 ||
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
            if (mission.delivery && (!at_depot(*ship, action.target) ||
                !depot_available(ship->id, action.target) ||
                !logistics.load(*mission.delivery, ship->id, action.target))) {
                return ActionOutcome::Rejected;
            }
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
            mission.visited.reserve(mission.visited.size() + 1);
            if (action.kind == ActionKind::Deliver && mission.delivery && (!at_depot(*ship, action.target) ||
                !depot_available(ship->id, action.target) ||
                !logistics.deliver(*mission.delivery, ship->id, action.target))) {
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
