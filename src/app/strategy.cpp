#include "sim/agents/agent_simulation.hpp"
#include <app/application.hpp>
#include <scenarios/strategy.hpp>
#include <scenarios/lr5.hpp>

#include <algorithm>
#include <iostream>

bool Application::start_strategy_session() {
    if (!presentation.lr5_demonstrations) return false;
    auto controller = std::make_unique<sim::AgentSimulation>(simulation_state,
        sim::CivilianSchedule{24, true, true});
    const auto demo = sim::create_strategy_scenario(simulation_state, *controller);
    strategy_orders.clear();
    strategy_cancellations.clear();
    strategy_ship = demo.ship;
    strategy_source = demo.source;
    strategy_destination = demo.target;
    civilian_agents = std::move(controller);
    return true;
}

int Application::run_strategy_session() {
    if (!start_strategy_session()) return 1;
    handle_observer_key(sf::Keyboard::F7);
    return run();
}

int Application::run_strategy_demo() {
    if (!presentation.lr5_demonstrations) return 1;
    scenarios::reset_lr5_strategy_demo(simulation_state, simulation_state.seed());
    refresh_session_beacon_labels();
    if (!start_strategy_session()) return 1;
    const auto pilot = simulation_state.active_spacecraft_id_value();
    const auto initial_revision = simulation_state.route_graph().revision();
    const auto source = *strategy_source;
    const auto target = *strategy_destination;
    const auto cargo = *strategy_ship;
    const auto* depot_node = simulation_state.route_graph().find_node_by_beacon(source);
    const auto* delivery_node = simulation_state.route_graph().find_node_by_beacon(target);
    std::optional<graph::EdgeId> shortcut;
    for (const auto& edge : simulation_state.route_graph().edges()) {
        if (edge.from_node_id == depot_node->id && edge.to_node_id == delivery_node->id && edge.gate_id) {
            shortcut = edge.id;
        }
    }
    if (!shortcut) return 1;
    const auto second_ship = scenarios::lr5_scout_ship;
    const auto* demo_ship = simulation_state.find_spacecraft(second_ship);
    if (!demo_ship || demo_ship->engines.empty() || second_ship == pilot || second_ship == cargo) return 1;
    simulation_state.set_ship_faction(second_ship, 1);
    handle_observer_key(sf::Keyboard::F7);
    handle_observer_key(sf::Keyboard::Enter);
    if (!strategy_confirming) return 1;
    handle_observer_key(sf::Keyboard::Escape);
    if (strategy_confirming || selected_strategy_receipt() ||
        civilian_agents->depots().at(source).reserved_out != 0) return 1;
    handle_observer_key(sf::Keyboard::Tab);
    if (strategy_ship != second_ship || selected_strategy_receipt()) return 1;
    handle_observer_key(sf::Keyboard::Tab);
    if (strategy_ship != cargo) return 1;
    handle_observer_key(sf::Keyboard::Enter);
    render();
    handle_observer_key(sf::Keyboard::Enter);
    const auto* draft_order = selected_strategy_receipt();
    if (!draft_order || draft_order->status != sim::DeliveryStatus::Queued) return 1;
    const auto cancelled = draft_order->id;
    handle_observer_key(sf::Keyboard::Delete);
    if (civilian_agents->delivery_order(cancelled)->status != sim::DeliveryStatus::Queued ||
        civilian_agents->depots().at(source).reserved_out != 0) return 1;
    civilian_agents->tick(simulation_state.tick());
    simulation_state.step(sim::constants::fixed_time_step,{});
    if (civilian_agents->delivery_order(cancelled)->status != sim::DeliveryStatus::Cancelled)
        return 1;
    handle_observer_key(sf::Keyboard::Enter);
    handle_observer_key(sf::Keyboard::Enter);
    const auto* receipt = selected_strategy_receipt();
    if (!receipt || receipt->id == cancelled || receipt->status != sim::DeliveryStatus::Queued)
        return 1;
    const auto order = receipt->id;
    bool closed = false, sandbox_seen = false, ship_seen = false, remote_seen = false;
    bool detour = false;
    while (simulation_state.tick() < 18'000 &&
        civilian_agents->delivery_order(order)->status != sim::DeliveryStatus::Delivered) {
        const auto* ship = simulation_state.find_spacecraft(cargo);
        const auto& warp = ship->warp_drive;
        if (!closed && warp.state == sim::WarpState::Opening &&
            warp.route.legs.front().edge == *shortcut) {
            closed = simulation_state.set_warp_edge_status(*shortcut, false, false);
            std::cout << "Strategy demo: closed EdgeId=" << shortcut->value
                      << ", revision " << initial_revision << " -> " << simulation_state.route_graph().revision() << '\n';
            handle_observer_key(sf::Keyboard::F6);
            observed_ship = cargo;
            update_observer_camera();
            sandbox_seen = observer_mode == ObserverMode::Sandbox;
        }
        if (closed && warp.state == sim::WarpState::Transit) {
            if (warp.route.legs.front().edge == *shortcut) return 1;
            detour = true;
            if (!ship_seen) {
                handle_observer_key(sf::Keyboard::Home);
                ship_seen = observer_mode == ObserverMode::Off;
            }
        }
        if (ship_seen && !remote_seen && ship->current_system_id ==
            simulation_state.find_star_system_for_beacon(target)->id) {
            remote_seen = true;
            handle_observer_key(sf::Keyboard::F7);
        }
        civilian_agents->tick(simulation_state.tick());
        simulation_state.step(sim::constants::fixed_time_step,{});
        if (simulation_state.tick() % 120 == 0) {
            process_events();
            if (!window.isOpen()) return 1;
            update_observer_camera();
            render();
        }
    }
    render();
    const auto& depots = civilian_agents->depots();
    const bool delivered = civilian_agents->delivery_order(order)->status == sim::DeliveryStatus::Delivered;
    const bool conserved = depots.at(source).stock == 15 && depots.at(target).stock == 1;
    const bool controller_preserved = pilot == simulation_state.active_spacecraft_id_value() &&
        civilian_agents->inspect(cargo)->permit.owner == agents::Controller::Agent;
    const bool other_mission = std::ranges::any_of(simulation_state.spacecrafts(), [&](const auto& ship) {
        const auto actor = civilian_agents->inspect(ship.id);
        return actor && actor->role == agents::Role::Scout && civilian_agents->complete(ship.id);
    });
    std::cout << "Strategy demo: delivered=" << delivered << ", detour=" << detour
              << ", remote=" << remote_seen << ", sandbox=" << sandbox_seen << ", ship=" << ship_seen
              << ", one_debit=" << conserved << ", same_controller=" << controller_preserved
              << ", scout=" << other_mission << ", tick=" << simulation_state.tick() << '\n';
    window.close();
    return closed && detour && remote_seen && sandbox_seen && ship_seen && delivered &&
        conserved && controller_preserved && other_mission ? 0 : 1;
}
