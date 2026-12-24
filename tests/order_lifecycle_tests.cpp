#include "world_geometry_fixture.hpp"
#include "scenarios/lr5.hpp"
#include <agents/execution.hpp>
#include <scenarios/strategy.hpp>

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <iostream>
#include <map>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using sim::DeliveryStatus;
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

struct Flight {
    sim::Simulation world = scenarios::make_lr5_simulation(871);
    sim::AgentSimulation controller{world, {24, true, true}};
    const sim::StrategyScenario route = sim::create_strategy_scenario(world, controller);

    void step() {
        controller.tick(world.tick());
        world.step(sim::constants::fixed_time_step,{});
    }

    std::uint64_t submit(bool reverse = false) {
        return controller.submit_delivery(route.ship, reverse ? route.target : route.source,
                                          reverse ? route.source : route.target, 1);
    }

    DeliveryStatus state(std::uint64_t order) const {
        return controller.delivery_order(order)->status;
    }

    void run_until(std::uint64_t order, DeliveryStatus status) {
        for (auto remaining = 18'000U; state(order) != status && remaining; --remaining) step();
        if (state(order) != status) {
            std::cerr << "seed=871 tick=" << world.tick() << " ship=" << route.ship << " order=" << order
                      << " status=" << static_cast<int>(state(order))
                      << " wanted=" << static_cast<int>(status) << '\n';
            throw std::logic_error("order did not reach expected state");
        }
    }

    void counts(std::uint64_t source, std::uint64_t destination, std::uint64_t out, std::uint64_t in) const {
        const auto& depots = controller.depots();
        const auto& from = depots.at(route.source);
        const auto& to = depots.at(route.target);
        require(from.stock == source && to.stock == destination &&
                from.reserved_out == out && to.reserved_in == in, "unbalanced depots");
    }
};

void queued_and_reserved_cancellation() {
    Flight flight;
    const auto waiting = flight.submit();
    const auto early_cancel = flight.controller.cancel_delivery(waiting);
    require(flight.state(waiting) == DeliveryStatus::Queued &&
            flight.controller.cancellation_receipt(early_cancel)->status == sim::CancellationStatus::Queued,
            "no side effect before tick");
    flight.counts(16, 0, 0, 0);
    flight.step();
    require(flight.state(waiting) == DeliveryStatus::Cancelled &&
            flight.controller.cancellation_receipt(early_cancel)->status == sim::CancellationStatus::Applied,
            "cancel queued before expensive lookup or assignment");

    const auto reserved = flight.submit();
    flight.step();
    require(flight.state(reserved) == DeliveryStatus::Reserved, "expected pre-pickup reservation");
    flight.counts(16, 0, 1, 1);
    sim::WorldGeometryFixture::find_ship_for_setup(flight.world, flight.route.ship)->set_fuel(5);
    flight.controller.configure_strategy(2);
    const auto foreign = flight.controller.cancel_delivery(reserved);
    flight.controller.configure_strategy(1);
    const auto cancel = flight.controller.cancel_delivery(reserved);
    const auto repeat = flight.controller.cancel_delivery(reserved);
    flight.step();
    require(flight.state(reserved) == DeliveryStatus::Cancelled &&
            flight.controller.cancellation_receipt(foreign)->status == sim::CancellationStatus::Denied &&
            flight.controller.cancellation_receipt(cancel)->status == sim::CancellationStatus::Applied &&
            flight.controller.cancellation_receipt(repeat)->status == sim::CancellationStatus::Denied,
            "foreign and repeated cancellation cannot change inventory");
    require(!flight.controller.complete(flight.route.ship) && flight.controller.can_dispatch(flight.route.ship),
            "cancelled assignment releases work without fake completion");
    flight.counts(16, 0, 0, 0);

    const auto critical = flight.submit();
    flight.step();
    require(flight.state(critical) == DeliveryStatus::Denied &&
            flight.controller.delivery_order(critical)->reason.find("сервис") != std::string::npos,
            "critical ship rejected before reserve even on zero-energy warp");
    for (unsigned i = 0; i != 480; ++i) flight.step();
    flight.counts(16, 0, 0, 0);
    sim::WorldGeometryFixture::find_ship_for_setup(flight.world, flight.route.ship)->set_fuel(24'000);
    const auto new_order = flight.submit();
    flight.run_until(new_order, DeliveryStatus::Delivered);
    flight.counts(15, 1, 0, 0);

    const auto reverse = flight.submit(true);
    const auto stale_cancel = flight.controller.cancel_delivery(new_order);
    flight.run_until(reverse, DeliveryStatus::InCargo);
    const auto invalid_cargo_cancel = flight.controller.cancel_delivery(reverse);
    flight.step();
    require(flight.state(reverse) == DeliveryStatus::InCargo &&
            flight.controller.cancellation_receipt(stale_cancel)->status == sim::CancellationStatus::Denied &&
            flight.controller.cancellation_receipt(invalid_cargo_cancel)->status == sim::CancellationStatus::Denied,
            "old receipt and cancellation cannot terminate a new onboard order");
    flight.run_until(reverse, DeliveryStatus::Delivered);
    flight.counts(16, 0, 0, 0);
}

void cancellation_wins_on_load_tick() {
    Flight control;
    const auto loaded = control.submit();
    control.run_until(loaded, DeliveryStatus::InCargo);
    const auto next_tick = control.world.tick();
    require(next_tick >= 2, "T33 measured load boundary");

    Flight race;
    const auto order = race.submit();
    while (race.world.tick() + 1 < next_tick) race.step();
    require(race.state(order) == DeliveryStatus::Reserved, "T33 same pre-load state");
    const auto cancel = race.controller.cancel_delivery(order);
    race.step();
    require(race.world.tick() == next_tick && race.state(order) == DeliveryStatus::Cancelled &&
        race.controller.cancellation_receipt(cancel)->status == sim::CancellationStatus::Applied,
        "T33 command accepted on Load tick is applied before the Load effect");
    race.counts(16, 0, 0, 0);
    for (unsigned i = 0; i != 20; ++i) race.step();
    race.counts(16, 0, 0, 0);
}

void cancel_accepted_approach() {
    Flight flight;
    require(flight.controller.add_depot(flight.route.transfer,2,8,2,0,sim::CargoKind::Propellant),
            "deadhead source depot");
    auto* ship = sim::WorldGeometryFixture::find_ship_for_setup(flight.world, flight.route.ship);
    ship->body.velocity.x += 8.0;
    const auto initial_fuel = ship->fuel_mass;
    const auto old = flight.controller.submit_delivery(flight.route.ship,
        flight.route.transfer,flight.route.target,1);
    for (unsigned i = 0; i != 120 && ship->fuel_mass == initial_fuel; ++i) flight.step();
    require(flight.state(old) == DeliveryStatus::Reserved && ship->fuel_mass < initial_fuel &&
            !ship->warp_drive.active(), "accepted physical steering before source warp admission");
    const auto cancel = flight.controller.cancel_delivery(old);
    flight.step();
    require(flight.state(old) == DeliveryStatus::Cancelled &&
            flight.controller.cancellation_receipt(cancel)->status == sim::CancellationStatus::Applied,
            "cancel reservation while existing approach remains physical");
    require(flight.controller.depots().at(flight.route.transfer).stock == 2 &&
            flight.controller.depots().at(flight.route.transfer).reserved_out == 0 &&
            flight.controller.depots().at(flight.route.target).reserved_in == 0, "approach cancellation has no cargo effect");
    for (unsigned i = 0; i != 1200 && !flight.controller.can_dispatch(flight.route.ship); ++i) flight.step();
    require(!ship->warp_drive.active() && flight.controller.can_dispatch(flight.route.ship),
            "accepted approach ends, no cancelled-order warp or next action");
    const auto fresh = flight.submit();
    flight.run_until(fresh, DeliveryStatus::Delivered);
    flight.counts(15,1,0,0);
}

void stale_authority() {
    Flight flight;
    const auto old = flight.submit();
    flight.controller.configure_strategy(2);
    flight.controller.configure_strategy(1);
    flight.step();
    require(flight.state(old) == DeliveryStatus::Denied, "queued permit survives no ownership epoch change");
    const auto live = flight.submit();
    flight.step();
    require(flight.state(live) == DeliveryStatus::Reserved, "new authority accepted");
    const auto old_cancel = flight.controller.cancel_delivery(live);
    require(flight.controller.request_control(flight.route.ship, agents::Controller::Player), "ship handoff setup");
    flight.step();
    require(flight.controller.cancellation_receipt(old_cancel)->status == sim::CancellationStatus::Denied,
            "control handoff must precede strategy validation");
    flight.counts(16, 0, 1, 1);
}

void independent_orders_and_competition() {
    Flight flight;
    const auto* anchor = flight.world.find_beacon(flight.route.source);
    const auto* system = flight.world.find_star_system_for_beacon(flight.route.source);
    const auto engines = flight.world.find_spacecraft(flight.route.ship)->engines;
    const auto second = flight.world.add_civilian_coaster(system->id, anchor->orbit.semi_major_axis,
        std::atan2(anchor->body.position.y, anchor->body.position.x) + 1e-4);
    auto* carrier = sim::WorldGeometryFixture::find_ship_for_setup(flight.world, second);
    sim::WorldGeometryFixture::set_cargo_capacity_for_setup(flight.world, carrier->id, 8);
    sim::WorldGeometryFixture::equip_engines(flight.world, second, engines);
    flight.world.set_ship_faction(second,1);
    const auto first = flight.controller.submit_delivery(flight.route.ship,flight.route.source,
        flight.route.target,8);
    const auto other = flight.controller.submit_delivery(second,flight.route.source,
        flight.route.target,8);
    const auto duplicate = flight.submit();
    flight.step();
    require(flight.state(first) == DeliveryStatus::Reserved && flight.state(other) == DeliveryStatus::Queued,
            "a single admission per tick");
    flight.step();
    require(flight.state(other) == DeliveryStatus::Reserved, "different ship admitted independently");
    flight.step();
    require(flight.state(duplicate) == DeliveryStatus::Denied, "occupied ship cannot take a second order");
    const auto& depots = flight.controller.depots();
    const auto& source = depots.at(flight.route.source);
    const auto& dest = depots.at(flight.route.target);
    require(source.stock == source.reserved_out && dest.reserved_in == 16 &&
            source.stock + 8U * (flight.state(first) == DeliveryStatus::InCargo) +
                8U * (flight.state(other) == DeliveryStatus::InCargo) == 16,
            "no duplicate outbound stock while two independent carriers compete");
}

void orders_require_physical_presence() {
    Flight flight;
    const auto id = flight.route.ship;
    const auto order = flight.submit();
    flight.step();
    require(flight.state(order) == DeliveryStatus::Reserved, "pre-load order reserved");
    const auto place = [&](std::uint32_t beacon, bool outside) {
        const auto* point = flight.world.find_beacon(beacon);
        auto* ship = sim::WorldGeometryFixture::find_ship_for_setup(flight.world, id);
        const sim::Vec2 offset{outside ? point->activation_radius + 10000.0 : 0.0, 0.0};
        ship->body.position = ship->previous_position = point->body.position + offset;
        ship->body.velocity = point->body.velocity;
    };
    place(flight.route.source, true);
    for (unsigned i = 0; i != 12; ++i) flight.step();
    require(flight.state(order) == DeliveryStatus::Reserved, "T05 storage cannot load at an old anchor");
    flight.counts(16, 0, 1, 1);
    place(flight.route.source, false);
    flight.run_until(order, DeliveryStatus::InCargo);
    const auto* ship = flight.world.find_spacecraft(id);
    const auto target_scene = flight.world.find_star_system_for_beacon(flight.route.target)->id;
    for (unsigned i = 0; i < 18'000 &&
        (ship->current_system_id != target_scene || ship->warp_drive.active()); ++i) flight.step();
    require(ship->current_system_id == target_scene && !ship->warp_drive.active() &&
            flight.state(order) == DeliveryStatus::InCargo, "T05 arrival reached before the delivery effect");
    place(flight.route.target, true);
    for (unsigned i = 0; i != 12; ++i) flight.step();
    require(flight.state(order) == DeliveryStatus::InCargo, "T05 remote storage cannot receive a cargo");
    flight.counts(15, 0, 0, 1);
    place(flight.route.target, false);
    flight.run_until(order, DeliveryStatus::Delivered);
    flight.counts(15, 1, 0, 0);
}

void cancel_during_transit() {
    Flight flight;
    require(flight.controller.add_depot(flight.route.transfer,2,8,2,0,sim::CargoKind::Propellant),
            "deadhead source depot");
    auto* ship = sim::WorldGeometryFixture::find_ship_for_setup(flight.world, flight.route.ship);

    const auto old=flight.controller.submit_delivery(flight.route.ship,flight.route.transfer,flight.route.target,1);
    for (unsigned i=0;i<2400 && ship->warp_drive.execution.state!=sim::WarpState::Transit;++i) flight.step();
    require(ship->warp_drive.execution.state==sim::WarpState::Transit && flight.state(old)==DeliveryStatus::Reserved,"transit");
    const auto request=flight.controller.cancel_delivery(old);
    flight.step();
    require(flight.state(old)==DeliveryStatus::Cancelled && flight.controller.cancellation_receipt(request)->status==sim::CancellationStatus::Applied,"cancel");
    require(flight.controller.depots().at(flight.route.transfer).reserved_out==0 && flight.controller.depots().at(flight.route.target).reserved_in==0,"reservations");
    require(ship->warp_drive.execution.state==sim::WarpState::Transit && !flight.controller.can_dispatch(flight.route.ship),"active transit");
    std::cout << "cancelled_in_transit=1 reservations=0 can_dispatch=0 tick=" << flight.world.tick() << std::endl;
    for (unsigned i=0;i<18000 && !flight.controller.can_dispatch(flight.route.ship);++i) flight.step();
    require(flight.controller.can_dispatch(flight.route.ship),"free");
    const auto next=flight.controller.submit_delivery(flight.route.ship,flight.route.transfer,flight.route.target,1);
    flight.run_until(next,DeliveryStatus::Delivered);
    require(flight.state(old)==DeliveryStatus::Cancelled,"history");
    std::cout << "new_delivered=1 old_cancelled=1 tick=" << flight.world.tick() << std::endl;
}

void destruction_releases_commitments() {
    for (const bool after_pickup : {false,true}) {
        Flight flight;
        const auto order = flight.submit();
        flight.run_until(order, after_pickup ? DeliveryStatus::InCargo : DeliveryStatus::Reserved);
        sim::WorldGeometryFixture::find_ship_for_setup(flight.world, flight.route.ship)->hit_points = 0;
        flight.step();
        flight.step();
        require(flight.state(order) == (after_pickup ? DeliveryStatus::Lost : DeliveryStatus::Cancelled),
                "destruction terminal outcome");
        require(flight.controller.cargo_lost() == (after_pickup ? 1U : 0U), "loss charged once");
        flight.counts(after_pickup ? 15 : 16, 0, 0, 0);
    }
}

void ledger_transaction_and_sequence() {
    sim::LogisticsLedger ledger;
    require(ledger.add(1,12,24,12) && ledger.add(2,12,24,12) &&
            ledger.add(3,12,24,12,sim::CargoKind::EnergyCells), "seed depots");
    const auto failed = ledger.submit(8,1,2,2,1);
    bool interrupted = false;
    try {
        ledger.reserve_and_assign(failed, [] { throw std::runtime_error("controlled assignment failure"); });
    } catch (const std::runtime_error&) {
        interrupted = true;
    }
    require(interrupted && ledger.get(failed)->status == DeliveryStatus::Queued && !ledger.busy(8) &&
            ledger.depots().at(1).reserved_out == 0 && ledger.depots().at(2).reserved_in == 0, "atomic failure");
    const auto incompatible = ledger.submit(9,1,3,1,1);
    require(!ledger.reserve(incompatible), "wrong resource type");
    constexpr unsigned seed = 1205;
    std::mt19937 random(seed);
    std::vector<std::uint64_t> ids{failed, incompatible};
    for (unsigned step = 0; step < 960; ++step) {
        const auto id = ids[random() % ids.size()];
        const auto* order = ledger.get(id);
        switch (random() % 6) {
            case 0: {
                const auto ship = 1U + random() % 8U;
                const auto source = 1U + random() % 3U;
                const auto dest = 1U + random() % 3U;
                const auto amount = 1U + random() % 6U;
                ids.push_back(ledger.submit(ship,source,dest,amount,1));
                break;
            }
            case 1: ledger.reserve(id); break;
            case 2: ledger.load(id,order->ship,order->source); break;
            case 3: ledger.deliver(id,order->ship,order->destination); break;
            case 4: ledger.abort(id); break;
            case 5: ledger.abort(id,true); break;
        }
        std::map<std::uint32_t,std::uint64_t> outgoing,incoming,active;
        std::uint64_t on_board{}, lost{}, stock{};
        for (const auto other : ids) {
            const auto* item = ledger.get(other);
            if (item->status == DeliveryStatus::Reserved) outgoing[item->source] += item->amount;
            if (item->status == DeliveryStatus::Reserved || item->status == DeliveryStatus::InCargo) {
                if (!active.emplace(item->ship,other).second) {
                    std::cerr << "seed=" << seed << " step=" << step << " ship=" << item->ship
                              << " order=" << other << '\n';
                    throw std::logic_error("two active orders on one ship");
                }
                incoming[item->destination] += item->amount;
            }
            if (item->status == DeliveryStatus::InCargo) on_board += item->amount;
            if (item->status == DeliveryStatus::Lost) lost += item->amount;
        }
        bool fair = active == ledger.commitments() && lost == ledger.lost();
        for (const auto& [beacon,depot] : ledger.depots()) {
            fair = fair && depot.stock >= depot.reserved_out && depot.stock <= depot.capacity &&
                depot.reserved_in <= depot.capacity - depot.stock &&
                depot.reserved_out == outgoing[beacon] && depot.reserved_in == incoming[beacon];
            stock += depot.stock;
        }
        if (!fair || stock + on_board + lost != 36) {
            std::cerr << "seed=" << seed << " step=" << step << " ship=" << order->ship
                      << " order=" << id << '\n';
            throw std::logic_error("independent ledger invariant failed");
        }
    }

    agents::PlanExecution plan;
    require(plan.replace({{agents::ActionKind::Survey,1,0}}),"first action");
    const auto old = plan.issue()->token;
    plan.reset();
    require(plan.replace({{agents::ActionKind::Survey,2,0}}),"second action");
    const auto fresh = plan.issue()->token;
    require(fresh != old && !plan.confirm(old,agents::ActionOutcome::Succeeded) &&
            plan.confirm(fresh,agents::ActionOutcome::Succeeded), "cross-mission token isolation");
}
}

namespace sim {
struct AgentReceiptTestAccess {
static void stale_receipt(){
    Flight f;
    auto token_for=[&](std::uint64_t id){
        for(unsigned i=0;i<18000;++i){
            f.step();
            auto a = f.controller.runtime.agents().find(f.route.ship);
            if(f.state(id)==DeliveryStatus::InCargo&&a&&a->plan.awaiting_token())return *a->plan.awaiting_token();
        }
        throw std::runtime_error("T30 no genuine issued action");
    };
    const auto one=f.submit(), old=token_for(one);
    f.run_until(one,DeliveryStatus::Delivered);
    f.counts(15,1,0,0);
    const auto two=f.submit(true), ongoing=token_for(two);
    require(one!=two&&old!=ongoing,"T30 independent orders and authentic tokens");
    auto& plan=f.controller.runtime.agents().find(f.route.ship)->plan;
    const auto cancel=f.controller.cancel_delivery(one);
    require(!plan.confirm(old,agents::ActionOutcome::Succeeded)&&plan.awaiting_token()==ongoing&&
      f.state(two)==DeliveryStatus::InCargo,"T30 actual old report rejected during new flight");
    const auto& depots=f.controller.depots();
    require(depots.at(f.route.source).stock==15&&depots.at(f.route.source).reserved_in==1&&
        depots.at(f.route.target).stock==0&&depots.at(f.route.target).reserved_out==0,
        "T30 reverse freight on board, incoming reserve at correct depot");
    f.run_until(two,DeliveryStatus::Delivered);
    require(f.controller.cancellation_receipt(cancel)->status==sim::CancellationStatus::Denied&&
        f.state(one)==DeliveryStatus::Delivered,"T30 repeated cancellation rejected");
    f.counts(16,0,0,0);
    std::cout<<"T30 PASS same ship, distinct receipts/tokens, stale report and cancellation inert\n";
}
};
}

int main() {
    sim::AgentReceiptTestAccess::stale_receipt();
    ledger_transaction_and_sequence();
    queued_and_reserved_cancellation();
    cancellation_wins_on_load_tick();
    stale_authority();
    cancel_accepted_approach();
    cancel_during_transit();
    destruction_releases_commitments();
    orders_require_physical_presence();
    independent_orders_and_competition();
}
