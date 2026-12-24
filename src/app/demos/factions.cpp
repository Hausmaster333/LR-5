#include "app/application.hpp"
#include "scenarios/lr5.hpp"
#include "factions/influence.hpp"

#include <algorithm>
#include <array>
#include <iostream>
#include <utility>

int Application::run_factions_demo() {
    const auto fail = [](const char* reason) {
        std::cerr << "Factions demo: " << reason << '\n';
        return 1;
    };
    constexpr factions::FactionId union_faction = 1;
    constexpr factions::FactionId traders = 2;
    constexpr factions::FactionId explorers = 3;
    if (!presentation.lr5_demonstrations) return fail("profile has no Factions roles");
    scenarios::reset_lr5_at_beacon(simulation_state, simulation_state.seed(), scenarios::lr5_interstellar_entry);
    refresh_session_beacon_labels();
    const auto& ship = simulation_state.active_spacecraft();
    const auto& beacons = simulation_state.active_star_system().navigation_beacons;
    const auto source = std::find_if(beacons.begin(), beacons.end(), [](const auto& beacon) {
        return beacon.id == scenarios::lr5_interstellar_entry;
    });
    const auto& graph = simulation_state.route_graph();
    const auto edge = std::find_if(graph.edges().begin(), graph.edges().end(), [&](const auto& item) {
        const auto* node = graph.find_node(item.from_node_id);
        const auto* to = graph.find_node(item.to_node_id);
        return source != beacons.end() && node && node->beacon_id == source->id &&
            to && to->beacon_id == scenarios::lr5_andromeda_beacon && item.departure_gate_id != 0;
    });
    if (source == beacons.end() || edge == graph.edges().end()) return fail("missing gateway");
    const auto* destination = graph.find_node(edge->to_node_id);
    const auto* system = destination ? simulation_state.find_star_system_for_beacon(destination->beacon_id) : nullptr;
    if (!destination || !system) return fail("missing destination");
    const auto target = destination->beacon_id;
    const auto gate = edge->departure_gate_id;
    const auto chosen_edge = edge->id;
    const factions::AccessObject object{factions::ObjectKind::Gate, gate};

    simulation_state.set_gate_policy(gate, {factions::AccessPolicy::Allied, union_faction});
    simulation_state.set_system_controller(system->id, union_faction);
    auto& diplomacy = simulation_state.diplomacy();
    diplomacy.set_allied(union_faction, traders, true);
    diplomacy.set_relationship(traders, union_faction, -40.0);
    diplomacy.set_relationship(union_faction, traders, 30.0);
    const auto preview = [&] {
        return simulation_state.preview_warp_routes_to_beacon(target, sim::RouteCostMode::Fast);
    };
    const auto includes_gate = [&](const auto& routes) {
        return std::any_of(routes.begin(), routes.end(), [&](const auto& route) {
            return std::any_of(route.legs.begin(), route.legs.end(), [&](const auto& leg) {
                return leg.edge == chosen_edge;
            });
        });
    };
    simulation_state.set_ship_faction(ship.id, union_faction);
    const auto owner = preview();
    const double owner_risk = simulation_state.edge_risk_for_ship(ship.id, *edge);
    simulation_state.set_ship_faction(ship.id, traders);
    const auto ally = preview();
    const double ally_risk = simulation_state.edge_risk_for_ship(ship.id, *edge);
    simulation_state.set_ship_faction(ship.id, explorers);
    const auto outsider = preview();
    if (!includes_gate(owner.routes) || !includes_gate(ally.routes) || includes_gate(outsider.routes)
        || !(ally_risk > owner_risk)) return fail("unexpected policy or risk result");

    const auto& nodes = graph.nodes();
    const auto dense = [&](std::uint32_t id) {
        return static_cast<std::size_t>(std::find_if(nodes.begin(), nodes.end(),
            [id](const auto& node) { return node.id == id; }) - nodes.begin());
    };
    const auto from_index = dense(edge->from_node_id);
    const auto to_index = dense(edge->to_node_id);
    const std::array sources{
        factions::InfluenceSource{union_faction, from_index, 1.0},
        factions::InfluenceSource{traders, from_index, 1.0},
        factions::InfluenceSource{explorers, from_index, 0.001},
    };
    simulation_state.set_gate_policy(gate, {factions::AccessPolicy::Closed, union_faction});
    const auto influence = simulation_state.faction_influence(sources, 0.0);
    simulation_state.set_gate_policy(gate, {factions::AccessPolicy::Allied, union_faction});
    if (factions::classify_influence(influence, from_index).status != factions::InfluenceStatus::Disputed
        || factions::classify_influence(influence, to_index).status != factions::InfluenceStatus::Neutral) {
        return fail("unexpected territory classes");
    }

    simulation_state.set_ship_faction(ship.id, traders);
    const auto route = std::find_if(ally.routes.begin(), ally.routes.end(), [&](const auto& item) {
        return item.legs.size() == 1 && item.legs.front().edge == chosen_edge;
    });
    if (route == ally.routes.end()) return fail("missing exact gateway leg");
    pending_routes = {*route};
    pending_target_beacon = target;
    select_pending_route(0);
    window.setTitle("M6 | Union and Traders: gate allowed | Explorers: denied | Origin: disputed");
    follow_ship();
    render();

    const double energy_before = ship.warp_energy_j;
    simulation_state.faction_permits().set(ship.id, object, false);
    simulation_state.step(sim::constants::fixed_time_step, {});
    if (includes_gate(preview().routes) ||
        simulation_state.start_warp_route_for_ship(ship.id, *route, false).success ||
        ship.warp_drive.active() || ship.warp_energy_j != energy_before) {
        return fail("stale route bypassed gate restriction or debited energy");
    }
    pending_routes.clear();
    pending_target_beacon.reset();
    window.setTitle("M6 | Traders: access revoked | stale route rejected | no energy debit");
    follow_ship();
    render();
    std::cout << "Factions demo: EdgeId=" << chosen_edge.value
              << ", owner and ally allowed, outsider and revoked ship denied"
              << ", risk owner=" << owner_risk << ", ally=" << ally_risk
              << ", origin=disputed, destination=neutral, no energy debit\n";
    window.close();
    return 0;
}

// Загружает текстуру из каталогов запуска
