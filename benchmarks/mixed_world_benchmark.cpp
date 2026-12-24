#include "scenarios/lr5.hpp"
#include <array>
#include <sim/navigation/hierarchical_navigation.hpp>
#include <scenarios/scaling.hpp>
#include <scenarios/strategy.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

struct PhysicalOutcome {
    std::uint32_t system{};
    sim::Vec2 position;
    sim::Vec2 velocity;
    double fuel{};
    double energy{};
    bool complete{};
};

struct Run {
    std::vector<PhysicalOutcome> outcomes;
    std::vector<double> tick_us;
    double wall_us{};
    std::uint64_t decisions{};
    std::uint64_t coast_steps{};
    std::uint64_t origin_stock{};
    std::uint64_t destination_stock{};
    std::uint64_t destination_reserve{};
    std::uint64_t loss{};
    bool parallel_transit{};
    unsigned transit_count{};
    std::array<sim::SimTick, 2> admitted{};
    std::array<sim::SimTick, 2> exited{};
    sim::SimTick service_tick{};
    sim::SimTick load_tick{};
    sim::SimTick delivered_tick{};
};

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

Run execute(unsigned seed, unsigned zones, bool scaled) {
    auto profile = scenarios::make_lr5();
    profile.keep_starting_asteroids = false;
    const auto client_profile = std::ranges::find(profile.models, profile.active_ship, &sim::ModelPlacement::id);
    require(client_profile != profile.models.end(), "mixed benchmark active client");
    client_profile->fuel = 10;

    sim::Simulation world(std::move(profile), seed);
    world.enable_isolated_coasting(scaled);
    sim::AgentSimulation agents(world, scaled ? sim::CivilianSchedule{24, true, true} : sim::CivilianSchedule{});
    const auto demo = sim::create_strategy_scenario(world, agents);
    auto observed = sim::populate_scale_world(world, agents, zones);

    // Один клиент действительной станции и второй корабль у общих ворот.
    const auto station = scenarios::require_lr5_solar_station(world).id;
    const auto local = scenarios::lr5_mercury_beacon;
    const auto client_id = world.active_spacecraft_id_value();
    require(agents.add_service({station, local, 40, 0}), "mixed benchmark station service");
    require(agents.assign(client_id, {client_id, agents::Role::Cargo, local, {local}}, local),
        "mixed benchmark station customer");
    const auto* anchor = world.find_beacon(demo.source);
    const auto* origin = world.find_star_system_for_beacon(demo.source);
    sim::Simulation::CivilianLoadout peer_loadout;
    peer_loadout.engines = world.active_spacecraft().engines;
    const auto peer = world.add_civilian_coaster(origin->id, anchor->orbit.semi_major_axis + 2.5e6,
        std::atan2(anchor->body.position.y, anchor->body.position.x), std::move(peer_loadout));
    world.set_ship_faction(peer, 1);
    sim::HierarchicalNavigation planner;
    const auto peer_plan = world.preview_hierarchical_for_ship(peer, demo.source, demo.target, planner);
    require(peer_plan.success && peer_plan.routes.front().legs.front().edge == demo.shortcut,
        "mixed benchmark competitor route");
    const auto order = agents.submit_delivery(demo.ship, demo.source, demo.target, 1);

    Run result;
    result.tick_us.reserve(4800);
    sim::WarpState prior_cargo = sim::WarpState::Idle;
    sim::WarpState prior_peer = sim::WarpState::Idle;
    const auto wall_start = Clock::now();
    bool submitted_peer = false;
    for (unsigned index = 0; index < 4800; ++index) {
        const auto start = Clock::now();
        const auto& carrier_warp = world.find_spacecraft(demo.ship)->warp_drive;
        if (!submitted_peer && carrier_warp.execution.state == sim::WarpState::Preparing) {
            require(world.start_warp_route_for_ship(peer, peer_plan.routes.front(), false).success,
                "mixed benchmark competitor command");
            submitted_peer = true;
        }
        agents.tick(world.tick());
        world.step(sim::constants::fixed_time_step, {});
        result.tick_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - start).count());
        if (!result.service_tick && world.find_spacecraft(client_id)->fuel_mass == 50)
            result.service_tick = world.tick();
        const auto status = agents.delivery_order(order)->status;
        if (!result.load_tick && status == sim::DeliveryStatus::InCargo) result.load_tick = world.tick();
        if (!result.delivered_tick && status == sim::DeliveryStatus::Delivered) result.delivered_tick = world.tick();
        for (auto id : {demo.ship, peer}) {
            const auto& warp = world.find_spacecraft(id)->warp_drive;
            if (warp.execution.state == sim::WarpState::Transit &&
                world.find_spacecraft(id == peer ? demo.ship : peer)->warp_drive.execution.state == sim::WarpState::Transit)
                result.parallel_transit = true;
            auto& prior = id == peer ? prior_peer : prior_cargo;
            const auto flight = id == peer ? 1U : 0U;
            if (warp.execution.state == sim::WarpState::Transit && warp.execution.state != prior) {
                ++result.transit_count;
                if (!result.admitted[flight]) result.admitted[flight] = warp.execution.admitted_tick;
            }
            if (prior == sim::WarpState::Transit && warp.execution.state == sim::WarpState::Exiting && !result.exited[flight])
                result.exited[flight] = world.tick();
            prior = warp.execution.state;
        }
    }
    result.wall_us = std::chrono::duration<double, std::micro>(Clock::now() - wall_start).count();
    // Проверяем результат, а не только наличие сущностей на входе.
    require(agents.delivery_order(order)->status == sim::DeliveryStatus::Delivered,
        "mixed benchmark delivery did not finish");
    require(world.find_spacecraft(client_id)->fuel_mass == 50, "mixed benchmark fuel service did not finish");
    const auto* arrival = world.find_star_system_for_beacon(demo.target);
    require(submitted_peer && result.parallel_transit && result.transit_count >= 2 &&
        world.find_spacecraft(peer)->current_system_id == arrival->id,
        "mixed benchmark parallel gate transit missing");
    result.origin_stock = agents.depots().at(demo.source).stock;
    result.destination_stock = agents.depots().at(demo.target).stock;
    result.destination_reserve = agents.depots().at(demo.target).reserved_in;
    result.loss = agents.cargo_lost();
    require(result.origin_stock == 15 && result.destination_stock == 1 &&
        result.destination_reserve == 0 && result.loss == 0, "mixed benchmark stock conservation");
    require(world.active_spacecraft_id_value() == client_id &&
        agents.inspection(demo.ship)->owner == agents::Controller::Agent,
        "mixed benchmark controller changed");
    observed.insert(observed.end(), {demo.ship, demo.scout, peer, client_id});
    for (auto id : observed) {
        const auto& ship = *world.find_spacecraft(id);
        result.outcomes.push_back({ship.current_system_id, ship.body.position, ship.body.velocity,
            ship.fuel_mass, ship.warp_energy_j, agents.complete(id)});
    }
    result.decisions = agents.stats().selected;
    result.coast_steps = world.coast_steps();
    return result;
}

void measure(unsigned zones, unsigned repeat) {
    const auto seed = 871 + repeat;
    auto first = execute(seed, zones, repeat % 2);
    auto second = execute(seed, zones, !(repeat % 2));
    if (repeat % 2) std::swap(first, second);
    require(first.outcomes.size() == second.outcomes.size() && first.parallel_transit == second.parallel_transit &&
        first.transit_count == second.transit_count && !first.coast_steps && second.coast_steps,
        "mixed benchmark mode event mismatch");
    require(first.admitted == second.admitted && first.exited == second.exited &&
        first.service_tick == second.service_tick && first.load_tick == second.load_tick &&
        first.delivered_tick == second.delivered_tick && first.service_tick && first.load_tick &&
        first.delivered_tick && first.admitted[0] && first.admitted[1] && first.exited[0] && first.exited[1],
        "mixed benchmark disagrees on authoritative event ticks");
    double position_delta = 0;
    double speed_delta = 0;
    for (std::size_t i = 0; i < first.outcomes.size(); ++i) {
        const auto& left = first.outcomes[i];
        const auto& right = second.outcomes[i];
        require(left.system == right.system && left.fuel == right.fuel && left.energy == right.energy &&
            left.complete == right.complete, "mixed benchmark mode outcome mismatch");
        position_delta = std::max(position_delta, (left.position - right.position).length());
        speed_delta = std::max(speed_delta, (left.velocity - right.velocity).length());
    }
    require(position_delta <= 0.02 && speed_delta <= 1e-6, "mixed benchmark motion tolerance");
    const auto print = [&](Run& run, const char* mode) {
        std::sort(run.tick_us.begin(), run.tick_us.end());
        const auto q = [&](double fraction) { return run.tick_us[static_cast<std::size_t>(
            fraction * (run.tick_us.size() - 1))]; };
        std::cout << zones << ',' << seed << ',' << repeat << ',' << mode << ',' << run.outcomes.size() << ','
                  << run.tick_us.size() << ',' << run.wall_us << ',' << q(.5) << ',' << q(.95) << ',' << q(.99)
                  << ',' << run.decisions << ',' << run.coast_steps << ',' << run.parallel_transit << ','
                  << run.transit_count << ',' << run.origin_stock << ',' << run.destination_stock << ','
                  << position_delta << ',' << speed_delta << ',' << run.admitted[0] << ',' << run.exited[0]
                  << ',' << run.admitted[1] << ',' << run.exited[1] << ',' << run.service_tick
                  << ',' << run.load_tick << ',' << run.delivered_tick << '\n';
    };
    print(first, "detailed");
    print(second, "scaled");
}

} // namespace

int main() {
    std::cout << "zones,seed,repeat,mode,ships,ticks,wall_us,p50_tick_us,p95_tick_us,p99_tick_us,decision_entries,"
                 "coast_steps,parallel_transit,admitted_transits,source_stock,destination_stock,position_delta_m,speed_delta_m_s,carrier_admit_tick,carrier_exit_tick,peer_admit_tick,peer_exit_tick,service_tick,load_tick,deliver_tick\n";
    for (auto zones : {8U, 24U, 64U}) {
        for (unsigned repeat = 0; repeat <= 5; ++repeat) measure(zones, repeat);
    }
}
