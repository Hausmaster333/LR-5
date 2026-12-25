#include "work_rules.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>
#include <utility>

namespace sim {

using namespace civilian_rules;

void AgentSimulation::build_observation_frame() {
    std::vector<agents::Contact> contacts;
    contacts.reserve(simulation.spacecrafts().size() + simulation.asteroids().size() + simulation.stations().size());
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
    auto mission = missions.at(agent.ship);
    if (mission.assignment.task.service) {
        const auto* station = simulation.find_docking_host(agent.ship);
        if (!station || !station->operational()) {
            cancel_service(agent.ship);
            missions.erase(agent.ship);
            return std::nullopt;
        }
        const auto& task = *mission.assignment.task.service;
        WorkReadiness readiness{{}, {}, 0, 0, 0, false};
        if (service_client_ready(station->id, task)) readiness.present_points.push_back(task.client);
        if (mission.knowledge.readiness != readiness) {
            mission.knowledge.readiness = std::move(readiness);
            ++mission.progress.revision;
            agent.plan.request_replan();
        }
        return agents::OwnState{station->id, static_cast<std::uint32_t>(station->current_system_id),
            location(station->body.position), 0.0, 0.0, 0.0, false, mission.assignment.task.id};
    }
    const auto* ship = simulation.find_spacecraft(agent.ship);
    if (!ship || !ship->alive()) {
        cancel_service(agent.ship);
        simulation.pin_coast_detail(agent.ship, false);
        missions.erase(agent.ship);
        return std::nullopt;
    }
    if (agent.role == agents::Role::Idle && !mission.execution.pending &&
        assess_needs(*ship, mission.execution.service_ticket != 0).kind == CrewNeed::None) {
        const auto local = ship->physically_present() ? std::optional<std::uint32_t>{ship->current_system_id} : std::nullopt;
        return agents::OwnState{ship->id, local, location(ship->body.position),
            ship->fuel_mass, ship->warp_energy_j, ship->hit_points, !ship->engines.empty(), 0};
    }
    if (mission.assignment.delivery) {
        const auto& order = *logistics.get(*mission.assignment.delivery);
        const auto port = delivery_loaded(agent.ship, mission) ? order.destination : order.source;
        const bool open = depot_available(agent.ship, port);
        const bool available = open && order.status != DeliveryStatus::Cancelled;
        if (mission.assignment.logistics_access != available) {
            mission.assignment.logistics_access = available;
            ++mission.progress.revision;
            agent.plan.request_replan();
            logistics.wait_reason(order.id, available ? "" : "Ожидание доступа к складу");
        }
    }
    const auto scene = ship->physically_present() ? std::optional<std::uint32_t>{ship->current_system_id} : std::nullopt;
    if (scene && !mission.execution.pending && !ship->warp_drive.active()) {
        std::optional<std::uint32_t> anchor;
        if (mission.assignment.delivery &&
            at_anchor(*ship, mission.assignment.task.pickup)) {
            anchor = mission.assignment.task.pickup;
        } else if (ship->docking) {
            const auto service = service_beacons.find(ship->docking->station_id);
            if (service != service_beacons.end()) anchor = service->second;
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
        if (anchor && *anchor != mission.assignment.route_anchor) {
            mission.assignment.route_anchor = *anchor;
            ++mission.progress.revision;
            agent.plan.request_replan();
        }
    }

    if (!mission.execution.pending && !ship->warp_drive.active()) {
        auto points = mission.assignment.task.objectives;
        if (mission.assignment.task.role == agents::Role::Cargo) points.push_back(mission.assignment.task.pickup);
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
        if (mission.knowledge.readiness != readiness) {
            mission.knowledge.readiness = std::move(readiness);
            ++mission.progress.revision;
            agent.plan.request_replan();
        }
    }

    agents::OwnState own{ship->id, scene, location(ship->body.position),
        ship->fuel_mass, ship->warp_energy_j, ship->hit_points, !ship->engines.empty(), mission.assignment.task.id};
    if (scene && !frame) build_observation_frame();
    auto observation = scene && frame ? frame->sense_checked(own, ship->radar_range,
        agents::ContactDetail::CountShips) : agents::ObservationResult{};
    if (mission.knowledge.observation != observation.status) {
        mission.knowledge.observation = observation.status;
        ++mission.progress.revision;
        agent.plan.request_replan();
    }
    auto& next = observation.contacts;
    if (mission.assignment.task.role == agents::Role::Scout && scene) {
        std::vector<std::uint32_t> blocked;
        for (auto point : mission.assignment.task.objectives) {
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
        if (blocked != mission.knowledge.blocked_objectives) {
            mission.knowledge.blocked_objectives = std::move(blocked);
            ++mission.progress.revision;
            agent.plan.request_replan();
        }
    }
    mission.knowledge.contact_count = observation.visible;

    const auto expired = std::erase_if(mission.knowledge.denied_access, [&](const auto& refusal) {
        return tick - refusal.second > status_lifetime;
    });
    if (expired) ++mission.progress.revision;
    const auto& graph = simulation.route_graph();
    if (mission.knowledge.published_topology != graph.topology_revision()) {
        if (!mission.assignment.task.local_charts)
            for (const auto& edge : graph.edges()) agent.navigation.publish_edge(edge.id);
        mission.knowledge.published_topology = graph.topology_revision();
        ++mission.progress.revision;
    }
    std::map<std::uint32_t, const agents::NavigationStep*> updates;
    if (mission.execution.pending) {
        const auto& route = mission.execution.pending->action.route;
        const auto first = mission.execution.next_leg + (in_warp_space(*ship) ? 1 : 0);
        for (auto i = first; i < route.size(); ++i)
            if (route[i].edge) updates.try_emplace(route[i].edge->value, &route[i]);
    }
    const auto refresh_edge = [&](const RouteEdge& edge, const agents::NavigationStep* remaining) {
        const auto state = simulation.passage_state(edge, agent.ship);
        const auto& weather = state.weather;
        auto risk = simulation.adjusted_risk(agent.ship, edge, state);
        // Изменения погоды публикуются ступенями, иначе один фронт сбрасывает план каждый тик.
        if (weather.strength > edge.conditions.storm) risk = std::ceil(risk * 10) / 10;
        if (weather.warning) risk += 0.5;
        const std::pair policy{simulation.edge_access_for_ship(agent.ship, edge), risk};
        if (state.available && state.integrity > 0 && policy.first && weather.blocked && weather.clears)
            mission.knowledge.reopening[edge.id.value] = weather.clears;
        else mission.knowledge.reopening.erase(edge.id.value);
        const auto previous = mission.knowledge.known_edge_policy.find(edge.id.value);
        if (previous == mission.knowledge.known_edge_policy.end() || previous->second != policy) {
            if (remaining && policy.first && std::abs(remaining->quote.metrics.hazard - policy.second) >= 0.01)
                mission.execution.route_cost_changed = true;
            mission.knowledge.known_edge_policy.insert_or_assign(edge.id.value, policy);
            if (policy.first) mission.knowledge.denied_access.erase(edge.id.value);
            ++mission.progress.revision;
        }
        const auto status = state.open() ? agents::GateStatus::Open : agents::GateStatus::Closed;
        const auto prior = agent.navigation.known(edge.id, tick, status_lifetime);
        const auto prohibited = [](auto fact) { return fact == agents::GateStatus::Closed; };
        if (agent.navigation.observe(edge.id, {status, tick, tick}, tick) &&
            (prohibited(prior.last_status) != prohibited(status) ||
                prior.freshness != agents::Freshness::Current)) ++mission.progress.revision;
    };
    const bool broadcast = tick % status_period == status_phase(agent);
    if (scene && mission.assignment.task.free_warp && (broadcast || mission.progress.refusal == WarpIssue::Storm) &&
        (!mission.knowledge.forecasts.empty() || !simulation.storms().empty())) {
        const auto* relay = simulation.map_beacon(mission.assignment.route_anchor);
        const bool linked = relay && relay->jump_available &&
            simulation.map_system_for_beacon(relay->id) == simulation.map_system(*scene) &&
            (ship->body.position - relay->body.position).length() <= std::max(ship->radar_range, relay->activation_radius);
        if (linked || (broadcast && !mission.assignment.task.local_charts)) {
            auto& reports = mission.knowledge.forecasts;
            reports.clear();
            for (auto id : simulation.storms()) {
                const auto& storm = *simulation.storm_by_id(id);
                const auto* galaxy = simulation.map_galaxy_for_system(*scene);
                if (storm.corridor || !galaxy || (mission.assignment.task.local_charts && storm.galaxy != galaxy->id)) continue;
                if (storm.predictable || storm.start <= tick) reports.push_back(storm);
            }
        }
    }
    if (broadcast && !mission.assignment.task.local_charts) {
        for (const auto& edge : graph.edges()) {
            const auto update = updates.find(edge.id.value);
            refresh_edge(edge, update != updates.end() ? update->second : nullptr);
        }
    } else {
        const auto* local = scene ? simulation.find_beacon(mission.assignment.route_anchor) : nullptr;
        const auto* local_system = local ? simulation.find_star_system_for_beacon(local->id) : nullptr;
        // Локальную карту ближайших переходов передаёт сам маяк в зоне активации.
        if (local_system && local_system->id == *scene && (ship->body.position - local->body.position).length()
                <= (mission.assignment.task.local_charts ? local->activation_radius : ship->radar_range)) {
            if (const auto* node = graph.find_node_by_beacon(local->id)) {
                const bool merge_route = !updates.empty();
                for (auto id : graph.outgoing_edges(node->id)) {
                    if (mission.assignment.task.local_charts) agent.navigation.publish_edge(id);
                    if (merge_route) updates.try_emplace(id.value, nullptr);
                    else if (const auto* edge = graph.find_edge(id)) refresh_edge(*edge, nullptr);
                }
            }
        }
        for (const auto& [id, remaining] : updates)
            if (const auto* edge = graph.find_edge(graph::EdgeId{id})) refresh_edge(*edge, remaining);
    }
    const auto need = assess_needs(*ship, mission.execution.service_ticket != 0);
    if (!mission.execution.service_ticket && need.kind == CrewNeed::None && mission.knowledge.home)
        return own;
    for (const auto& [id, point] : service_beacons) {
        const auto& service = station_service(id);
        const bool local = std::ranges::any_of(next, [&](const auto& contact) {
            return contact.id == id;
        });
        const bool subscribed = mission.execution.reserved_station == id ||
            (mission.execution.pending && mission.execution.pending->action.kind == agents::ActionKind::Travel &&
             mission.execution.pending->action.target == point);
        if (!local && !subscribed && !broadcast) continue;
        const bool allowed = simulation.station_access_for_ship(agent.ship, id);
        const std::pair live{allowed && service.service_available(agents::ServiceKind::Refuel),
                             allowed && service.service_available(agents::ServiceKind::Repair)};
        const auto prior = mission.knowledge.known_services.find(id);
        const bool repairing = need.kind == CrewNeed::Repair;
        const bool lost_current_service = prior != mission.knowledge.known_services.end() &&
            (repairing ? prior->second.available.second && !live.second :
                         prior->second.available.first && !live.first);
        const bool changed = prior == mission.knowledge.known_services.end() || prior->second.available != live;
        mission.knowledge.known_services.insert_or_assign(id, ServiceNotice{live, tick});
        if (changed) {
            ++mission.progress.revision;
            if (subscribed && lost_current_service && mission.execution.pending &&
                mission.execution.pending->action.kind == agents::ActionKind::Travel) agent.plan.request_replan();
        }
    }
    return own;
}

NavigationView AgentSimulation::knowledge_graph(const agents::AgentRead& agent, bool reserve) const {
    const auto mission = missions.at(agent.ship);
    const auto& policies = mission.knowledge.known_edge_policy;
    const auto& network = simulation.route_graph();
    NavigationView snapshot(network);
    const bool local = mission.assignment.task.local_charts;
    if (local) {
        auto& visible = snapshot.visible_nodes.emplace();
        for (const auto& [id, policy] : policies) {
            if (const auto* edge = network.find_edge({id})) {
                visible.insert(edge->from_node_id);
                visible.insert(edge->to_node_id);
            }
        }
    }
    const auto& denied = mission.knowledge.denied_access;
    const auto* vessel = simulation.find_spacecraft(agent.ship);
    const auto protection = vessel ? vessel->warp_drive.settings.storm_protection : 0;
    if (!mission.knowledge.forecasts.empty()) snapshot.free_passage = [this, &reports = mission.knowledge.forecasts, protection](auto from, auto to) {
        const auto* galaxy = simulation.map_galaxy_for_system(from);
        if (!galaxy || from == to) return true;
        for (const auto& storm : reports) {
            if (storm.galaxy != galaxy->id) continue;
            const auto strength = storm.exposure(simulation.map_system(from)->interstellar_position_ly,
                                                simulation.map_system(to)->interstellar_position_ly, now);
            if (storm_blocks(strength, protection)) return false;
        }
        return true;
    };
    snapshot.evaluate = [this, &navigation = agent.navigation, &policies, &denied, local, reserve](const RouteEdge& edge, travel::Link& link) {
        const auto policy = policies.find(edge.id.value);
        if (local && policy == policies.end()) return false;
        // Фактическое состояние ворот проверяется только при допуске.
        link.open = navigation.route_use(edge.id, now, status_lifetime, reserve) != agents::RouteUse::Excluded &&
            !denied.contains(edge.id.value);
        link.allowed = policy == policies.end() ? reserve : policy->second.first;
        link.metrics.hazard = policy == policies.end() ? 0.0 : policy->second.second;
        return true;
    };
    return snapshot;
}

void AgentSimulation::learn_refusal(std::uint32_t ship, Mission& mission, WarpIssue issue) {
    mission.progress.refusal = issue;
    if (!mission.execution.pending || mission.execution.next_leg >= mission.execution.pending->action.route.size()) return;
    const auto& segment = mission.execution.pending->action.route[mission.execution.next_leg];
    if (!segment.edge) return;
    if (issue == WarpIssue::GateClosed || issue == WarpIssue::Storm) {
        auto agent = runtime.agents().find(ship);
        if (agent && agent->navigation.observe(*segment.edge,
                {agents::GateStatus::Closed, now, now}, now)) ++mission.progress.revision;
    } else if (issue == WarpIssue::AccessDenied) {
        if (mission.knowledge.denied_access.try_emplace(segment.edge->value, now).second) ++mission.progress.revision;
    }
}

}
