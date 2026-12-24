#include "world_geometry_fixture.hpp"
#include "scenarios/lr5.hpp"
#include <scenarios/strategy.hpp>
#include <stdexcept>

namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
}

int main() {
    sim::LogisticsLedger ledger;
    require(ledger.add(1,8,12,4) && ledger.add(2,2,7,5), "depots");
    require(ledger.depots().at(2).shortage() == 3 && ledger.supply(1,1) && ledger.consume(1,1) &&
        ledger.depots().at(1).supplied == 1 && ledger.depots().at(1).consumed == 1, "explicit stock flows");
    require(ledger.add(3,0,9,1,sim::CargoKind::RepairSupplies), "typed depot");
    const auto wrong_kind = ledger.submit(4,1,3,1,1);
    require(!ledger.reserve(wrong_kind), "incompatible supplies cannot be mixed");
    const auto stale = ledger.submit(4, 1, 2, 4, 1, sim::DeliveryPurpose::Supply);
    require(!ledger.reserve(stale) && !ledger.busy(4), "supply respects desired stock");
    const auto first = ledger.submit(4,1,2,4,1);
    const auto excess = ledger.submit(5,1,2,2,1);
    require(ledger.reserve(first) && !ledger.reserve(excess), "protected capacity");
    require(!ledger.consume(1,5) && !ledger.supply(2,2), "existing reservations protect circulation");
    require(ledger.depots().at(1).stock == 8 && ledger.depots().at(1).reserved_out == 4, "reservation isn't cargo");
    require(!ledger.load(first,5,1) && ledger.load(first,4,1) && !ledger.load(first,4,1), "only one live pickup");
    require(!ledger.abort(first) && !ledger.deliver(first,4,1) &&
        ledger.deliver(first,4,2) && !ledger.deliver(first,4,2), "idempotent delivery");
    const auto lost = ledger.submit(7,2,1,1,1);
    require(ledger.reserve(lost) && ledger.load(lost,7,2) &&
        ledger.abort(lost,true) && !ledger.abort(lost,true) && ledger.lost() == 1, "explicit once-only loss");

    auto world = scenarios::make_lr5_simulation(871);
    sim::AgentSimulation agents(world,{24,true,true});
    const auto demo = sim::create_strategy_scenario(world,agents);
    sim::HierarchicalNavigation hierarchy;
    sim::HierarchyResult witness;
    const auto route = world.preview_hierarchical_for_ship(demo.ship,demo.source,demo.target,hierarchy,&witness);
    require(sim::travel_profile(sim::RouteCostMode::Fast).hazard_weight > 0 &&
        sim::travel_profile(sim::RouteCostMode::EarliestArrival).hazard_weight == 0,
        "public Fast profile continues to account for risk");
    require(route.success && route.routes.front().cost_mode == sim::RouteCostMode::EarliestArrival && witness.status == sim::HierarchyStatus::Found &&
        route.routes.front().legs.size() == 1 && route.routes.front().legs.front().edge == demo.shortcut,
        "real portal chooses the direct edge");
    const auto copied_engines = world.find_spacecraft(demo.ship)->engines;
    const auto* source_system = world.find_star_system_for_beacon(demo.source);
    const auto far = world.add_civilian_coaster(source_system->id, 2.52e9, 0);
    world.set_ship_faction(far, 1);
    sim::WorldGeometryFixture::equip_engines(world, far, copied_engines);
    sim::WorldGeometryFixture::set_cargo_capacity_for_setup(world, far, 8);
    const auto off_beacon = agents.submit_delivery(far,demo.source,demo.target,1);
    const auto unauthorized = agents.submit_delivery(world.active_spacecraft_id_value(),demo.source,demo.target,1);
    const auto oversized = agents.submit_delivery(demo.ship,demo.source,demo.target,9);
    const auto accepted = agents.submit_delivery(demo.ship,demo.source,demo.target,1);
    const auto repeat = agents.submit_delivery(demo.ship,demo.source,demo.target,1);
    require(agents.delivery_order(accepted)->status == sim::DeliveryStatus::Queued, "deferred command");
    bool closed = false, detoured = false, in_transit = false;
    const auto player = world.active_spacecraft_id_value();
    while (world.tick() < 18'000 && agents.delivery_order(accepted)->status != sim::DeliveryStatus::Delivered) {
        const auto* carrier = world.find_spacecraft(demo.ship);
        const auto& warp = carrier->warp_drive;
        if (!closed && warp.execution.state == sim::WarpState::Opening &&
            warp.execution.route.legs.front().edge == demo.shortcut) {
            require(agents.delivery_order(accepted)->status == sim::DeliveryStatus::InCargo, "cargo before departure");
            closed = world.set_warp_edge_status(demo.shortcut,false,false);
            const auto bypass = world.preview_hierarchical_for_ship(demo.ship,demo.source,demo.target,hierarchy,&witness);
            require(bypass.success && !witness.snapshot_reused && bypass.routes.front().legs.size() == 2,
                "closure invalidates shortcut and expands two concrete edges");
        }
        if (warp.execution.state == sim::WarpState::Transit) {
            in_transit = true;
            require(warp.execution.route.legs.front().edge != demo.shortcut, "closed gate never entered");
        }
        if (carrier->current_system_id == world.find_star_system_for_beacon(demo.transfer)->id) detoured = true;
        agents.tick(world.tick());
        world.step(sim::constants::fixed_time_step,{});
    }
    require(closed && detoured && in_transit, "opening closure must invoke actual remote reroute");
    require(agents.delivery_order(off_beacon)->status == sim::DeliveryStatus::Denied &&
        agents.delivery_order(unauthorized)->status == sim::DeliveryStatus::Denied &&
        agents.delivery_order(oversized)->status == sim::DeliveryStatus::Denied &&
        agents.delivery_order(repeat)->status == sim::DeliveryStatus::Denied, "authority and duplicate dispatch");
    require(agents.delivery_order(accepted)->status == sim::DeliveryStatus::Delivered, "destination received cargo");
    require(agents.complete(demo.scout), "other faction's scout is active in the same world");
    const auto& stock = agents.depots();
    require(stock.at(demo.source).stock == 15 && stock.at(demo.target).stock == 1 &&
        !stock.at(demo.source).reserved_out && !stock.at(demo.target).reserved_in && !agents.cargo_lost(),
        "conservation and once-only transfer");
    require(world.active_spacecraft_id_value() == player &&
        agents.inspect(demo.ship)->permit.owner == agents::Controller::Agent,
        "command never transfers control");

    auto restricted = scenarios::make_lr5_simulation(871);
    sim::AgentSimulation controller(restricted);
    const auto& beacons = scenarios::require_lr5_solar_system(restricted).navigation_beacons;
    const auto origin = std::ranges::find(beacons, "Earth: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    const auto end = std::ranges::find(beacons, "Mars: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
    require(origin != beacons.end() && end != beacons.end(), "station fixture points");
    const auto station = scenarios::require_lr5_solar_station(restricted).id;
    const auto npc = restricted.spacecrafts().at(1).id;
    auto* carrier = sim::WorldGeometryFixture::find_ship_for_setup(restricted, npc);
    if (carrier->docked()) restricted.try_toggle_docking_for_ship(npc);
    carrier->body.position = carrier->previous_position = origin->body.position;
    carrier->body.velocity = origin->body.velocity;
    sim::WorldGeometryFixture::set_cargo_capacity_for_setup(restricted, carrier->id, 2);
    restricted.set_ship_faction(npc,1);
    controller.configure_strategy(1);
    require(controller.add_depot(origin->id,4,8,2,station) &&
        controller.add_depot(end->id,0,8,4,station), "station-linked depot fixture");
    const auto awaiting = controller.submit_delivery(npc,origin->id,end->id,1);
    controller.tick(0);
    require(controller.delivery_order(awaiting)->status == sim::DeliveryStatus::Reserved,
        "stock reserved before the pickup phase");
    restricted.set_station_policy(station, {factions::AccessPolicy::Closed,1});
    restricted.step(sim::constants::fixed_time_step,{});
    controller.tick(restricted.tick());
    require(controller.delivery_order(awaiting)->status == sim::DeliveryStatus::Cancelled &&
        controller.depots().at(origin->id).stock == 4 && !controller.depots().at(origin->id).reserved_out &&
        !controller.depots().at(end->id).reserved_in, "pre-pickup access loss releases both reservations");

    restricted.set_station_policy(station, {factions::AccessPolicy::PublicAccess,1});
    const auto advance = [&] {
        restricted.step(sim::constants::fixed_time_step,{});
        controller.tick(restricted.tick());
    };
    for (unsigned i = 0; i != 240; ++i) advance();
    require(controller.can_dispatch(npc) && !controller.complete(npc),
            "restored permit makes the cancelled ship ready without fictional completion");
    const auto next = controller.submit_delivery(npc,origin->id,end->id,1);
    for (unsigned i = 0; i != 120 &&
         controller.delivery_order(next)->status != sim::DeliveryStatus::InCargo; ++i) advance();
    require(controller.delivery_order(next)->status == sim::DeliveryStatus::InCargo &&
        controller.depots().at(origin->id).stock == 3 && controller.depots().at(end->id).reserved_in == 1,
        "new M8 mission loaded exactly once after pre-pickup cancellation");
    restricted.set_station_policy(station, {factions::AccessPolicy::Closed,1});
    for (unsigned i = 0; i != 240; ++i) advance();
    require(controller.delivery_order(next)->status == sim::DeliveryStatus::InCargo &&
        controller.depots().at(origin->id).stock == 3 && controller.depots().at(end->id).stock == 0 &&
        controller.depots().at(end->id).reserved_in == 1, "recipient denial retains onboard cargo and inbound commitment");
    restricted.set_station_policy(station, {factions::AccessPolicy::PublicAccess,1});
    for (unsigned i = 0; i != 30'000 &&
         controller.delivery_order(next)->status != sim::DeliveryStatus::Delivered; ++i) advance();
    require(controller.delivery_order(next)->status == sim::DeliveryStatus::Delivered &&
        controller.depots().at(origin->id).stock == 3 && controller.depots().at(end->id).stock == 1 &&
        !controller.depots().at(origin->id).reserved_out &&
        !controller.depots().at(end->id).reserved_in, "same ship resumes real delivery after access restoration");
}
