#include "agent_work_rules.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>
#include <utility>

namespace sim {

using namespace civilian_rules;

void AgentSimulation::build_observation_frame() {
    std::vector<agents::Contact> contacts;
    const auto add = [&](auto id, auto scene, auto point, auto kind) {
        contacts.push_back({id, scene, point, kind});
    };
    for (const auto& ship : simulation.spacecrafts()) {
        if (ship.physically_present()) {
            add(ship.id, ship.current_system_id, location(ship.body.position), agents::ContactKind::Ship);
        }
    }
    for (const auto& rock : simulation.asteroids()) {
        if (rock.alive) add(rock.id, rock.current_system_id, location(rock.body.position), agents::ContactKind::Asteroid);
    }
    for (const auto& station : simulation.stations()) {
        add(station.id, station.current_system_id, location(station.body.position), agents::ContactKind::Station);
    }
    frame.emplace(contacts);
}

std::optional<agents::OwnState> AgentSimulation::observe(agents::AgentRecord& agent, std::uint64_t tick) {
    const auto* ship = simulation.find_spacecraft(agent.ship);
    if (!ship || !ship->alive()) {
        cancel_service(agent.ship);
        simulation.pin_coast_detail(agent.ship, false);
        missions.erase(agent.ship);
        return std::nullopt;
    }
    auto& mission = missions.at(agent.ship);
    if (mission.delivery) {
        const auto& order = *logistics.get(*mission.delivery);
        const auto port = delivery_loaded(mission) ? order.destination : order.source;
        const bool open = depot_available(agent.ship, port);
        const bool available = open && order.status != DeliveryStatus::Cancelled;
        if (mission.logistics_access != available) {
            mission.logistics_access = available;
            ++mission.revision;
            agent.plan.request_replan();
            logistics.wait_reason(order.id, available ? "" : "Ожидание доступа к складу");
        }
    }
    const auto scene = ship->physically_present() ? std::optional{ship->current_system_id} : std::nullopt;
    if (scene && !mission.pending && !ship->warp_drive.active()) {
        std::optional<std::uint32_t> anchor;
        if (mission.delivery &&
            at_depot(*ship, logistics.get(*mission.delivery)->source)) {
            anchor = logistics.get(*mission.delivery)->source;
        } else if (ship->docking) {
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
        if (anchor && *anchor != mission.route_anchor) {
            mission.route_anchor = *anchor;
            ++mission.revision;
            agent.plan.request_replan();
        }
    }

    if (!mission.pending && !ship->warp_drive.active()) {
        auto points = mission.task.objectives;
        if (mission.task.role == agents::Role::Cargo) points.push_back(mission.task.pickup);
        std::ranges::sort(points);
        points.erase(std::unique(points.begin(), points.end()), points.end());
        WorkReadiness readiness{{}, {}, whole(ship->fuel_mass), whole(ship->warp_energy_j),
            whole(ship->hit_points), !ship->engines.empty()};
        for (const auto point : points) {
            if (at_work_point(*ship, mission, point)) readiness.present_points.push_back(point);
            const auto* beacon = simulation.find_beacon(point);
            const auto* system = simulation.find_star_system_for_beacon(point);
            if (beacon && system && scene == system->id &&
                (ship->body.position - beacon->body.position).length() <= beacon->activation_radius + 2000.0)
                readiness.reachable_points.push_back(point);
        }
        if (mission.readiness != readiness) {
            mission.readiness = std::move(readiness);
            ++mission.revision;
            agent.plan.request_replan();
        }
    }

    agents::OwnState own{ship->id, scene, location(ship->body.position),
        ship->fuel_mass, ship->warp_energy_j, ship->hit_points, !ship->engines.empty(), mission.task.id};
    if (scene && !frame) build_observation_frame();
    auto observation = scene && frame ? frame->sense_checked(own, ship->radar_range) : agents::ObservationResult{};
    if (mission.observation != observation.status) {
        mission.observation = observation.status;
        ++mission.revision;
        agent.plan.request_replan();
    }
    auto& next = observation.contacts;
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
    if (mission.published_topology != graph.topology_revision()) {
        for (const auto& edge : graph.edges()) agent.navigation.publish_edge(edge.id);
        mission.published_topology = graph.topology_revision();
        ++mission.revision;
    }
    std::map<std::uint32_t, const agents::NavigationStep*> updates;
    if (mission.pending) {
        const auto& route = mission.pending->action.route;
        const auto first = mission.next_leg + (in_warp_space(*ship) ? 1 : 0);
        for (auto i = first; i < route.size(); ++i)
            if (route[i].edge) updates.try_emplace(route[i].edge->value, &route[i]);
    }
    const auto refresh_edge = [&](const RouteEdge& edge, const agents::NavigationStep* remaining) {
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
    };
    if (tick % status_period == 0) {
        for (const auto& edge : graph.edges()) {
            const auto update = updates.find(edge.id.value);
            refresh_edge(edge, update != updates.end() ? update->second : nullptr);
        }
    } else {
        const auto* local = scene ? simulation.find_beacon(mission.route_anchor) : nullptr;
        const auto* local_system = local ? simulation.find_star_system_for_beacon(local->id) : nullptr;
        if (local_system && local_system->id == *scene && (ship->body.position - local->body.position).length() <= ship->radar_range) {
            if (const auto* node = graph.find_node_by_beacon(local->id))
                for (auto id : graph.outgoing_edges(node->id)) updates.try_emplace(id.value, nullptr);
        }
        for (const auto& [id, remaining] : updates)
            if (const auto* edge = graph.find_edge(graph::EdgeId{id})) refresh_edge(*edge, remaining);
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

}
