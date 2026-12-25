#include "scenarios/frontier_models.hpp"
#include "sim/world/frontier.hpp"
#include "graph_test_support.hpp"
#include "world_geometry_fixture.hpp"

namespace {

using graph_tests::expect;
using namespace sim;

Frontier scene(WorkPolicy policy, std::uint32_t ports = 2, std::size_t ships = 2, std::size_t local = 0) {
    UniversePlan plan;
    plan.seed = 123;
    plan.galaxies = {{1, "Local", {}, {GalaxyShape::Disk, 10, 1}, 0, ports}};
    SettlementPlan settings;
    settings.start = FleetStart::Autonomous;
    settings.models = scenarios::frontier_models(8, false);
    settings.settlements = ports;
    settings.fleet = ships;
    settings.local_ports = local;
    settings.service_fuel = 50000;
    settings.service_repairs = 100;
    settings.reach_ly = 1000;
    settings.corridor_speed_ly_s = 24;
    settings.replenishment_seconds = 1000;
    settings.work_policy = [policy](auto) { return policy; };
    return Frontier(plan, settings);
}

void work_market(WorkPolicy policy, WorkSource source, bool published) {
    auto game = scene(policy);
    const auto& target = game.outposts().back();
    if (!published) expect(game.set_station_control(target.station, StationControl::Passive), "passive consumer");
    auto& ai = game.civilians();
    const auto id = game.outposts().front().ships.front();
    expect(bool(ai.inspect(id)) == (policy != WorkPolicy::Uncrewed), "scenario configures controller");
    for (int i = 0; i < 3 * int(travel::ticks_per_second); ++i) game.step();
    const auto* receipt = ai.delivery_order(1);
    if (source == WorkSource::None) {
        expect(!receipt, "no automatic job without authority or offer");
        return;
    }
    expect(receipt && receipt->status == DeliveryStatus::Reserved && ai.activity(receipt->ship)->source == source,
        "work provenance and acceptance");
    expect(!ai.delivery_order(2) && ai.depots().at(target.depot).reserved_in == 8,
        "one exclusive shipment");
}

void demand_after_delivery() {
    auto game = scene(WorkPolicy::Initiative, 2, 1);
    auto& ai = game.civilians();
    const auto& home = game.outposts().front();
    const auto ship = home.ships.front();
    for (int i = 0; i < 180 * int(travel::ticks_per_second); ++i) {
        game.step();
        const auto activity = ai.activity(ship);
        if (!activity->idle && activity->source == WorkSource::Demand) {
            expect(game.stats().delivered == 1 && activity->goal_beacon == home.beacon &&
                !game.world().find_spacecraft(ship)->cargo_lots, "relocate empty to the unstaffed producer");
            return;
        }
    }
    expect(false, "missing empty shift at producer");
}

void alternate_parking() {
    auto game = scene(WorkPolicy::Contracts, 2, 1, 1);
    const auto& ports = game.outposts();
    expect(ports.size() == 4, "hub and local station in each system");
    for (const auto& port : ports)
        expect(game.set_station_control(port.station, StationControl::Passive), "quiet scenario");
    auto& ai = game.civilians();
    const auto ship = ports[0].ships.front();
    expect(ai.assign(ship, {11, agents::Role::Scout, 0, {ports[3].beacon}}, ports[0].beacon),
        "survey away from base");
    game.world().set_station_policy(ports[0].station, {factions::AccessPolicy::Closed, ports[0].owner});
    for (int i = 0; i < 300 * int(travel::ticks_per_second); ++i) {
        game.step();
        const auto activity = ai.activity(ship);
        if (activity->source == WorkSource::Parking) {
            expect(activity->goal_beacon == ports[2].beacon && !ai.delivery_order(1),
                "alternate parking at the available hub in the current system");
            return;
        }
    }
    expect(false, "no alternate parking after survey");
}

void admission_after_delivery() {
    auto game = scene(WorkPolicy::Contracts, 2, 1);
    game.step();
    expect(game.set_station_control(game.outposts().front().station, StationControl::Passive),
        "no follow-up extraction shift at home");
    auto& ai = game.civilians();
    const auto& home = game.outposts().front();
    const auto ship = home.ships.front();
    for (int i = 0; i < 180 * int(travel::ticks_per_second) && !game.stats().delivered; ++i) game.step();
    expect(game.stats().delivered == 1, "arrival at customer");
    game.world().set_station_policy(home.station, {factions::AccessPolicy::Closed, home.owner});
    for (int i = 0; i < 5 * int(travel::ticks_per_second); ++i) game.step();
    expect(ai.activity(ship)->idle && game.world().find_spacecraft(ship)->physically_present_in(game.outposts().back().system),
        "wait when home denies access and there is no alternate port");
    game.world().set_station_policy(home.station, {factions::AccessPolicy::PublicAccess, home.owner});
    for (int i = 0; i < 3 * int(travel::ticks_per_second); ++i) game.step();
    expect(ai.activity(ship)->source == WorkSource::Home && !ai.activity(ship)->idle,
        "return once access is restored");
}

void after_delivery() {
    auto game = scene(WorkPolicy::Contracts, 2, 1);
    game.step();
    expect(game.set_station_control(game.outposts().front().station, StationControl::Passive),
        "no follow-up extraction shift at home");
    auto& ai = game.civilians();
    const auto& home = game.outposts().front();
    const auto ship = home.ships.front();
    expect(!ai.attach(ship, home.beacon, WorkPolicy::Dispatch), "one crew per ship");
    const auto permit = ai.inspect(ship)->permit;
    bool returning = false;
    for (int i = 0; i < 360 * int(travel::ticks_per_second); ++i) {
        game.step();
        if (!game.stats().delivered) continue;
        const auto activity = ai.activity(ship);
        returning |= activity->source == WorkSource::Home && !activity->idle;
        if (returning && activity->idle) break;
    }
    expect(game.stats().delivered == 1 && returning && ai.activity(ship)->idle &&
        game.world().find_spacecraft(ship)->physically_present_in(home.system), "return after delivery");
    expect(ai.inspect(ship)->permit == permit && !ai.delivery_order(2), "same crew waits without a second order");
}

void critical_fuel_before_work() {
    auto game = scene(WorkPolicy::Initiative, 1, 1);
    const auto id = game.outposts().front().ships.front();
    auto* ship = WorldGeometryFixture::find_ship_for_setup(game.world(), id);
    ship->set_fuel(10);
    for (int i = 0; i < 30 * int(travel::ticks_per_second); ++i) game.step();
    expect(ship->fuel_mass == 10 && !ship->docked() && !ship->docking_assist,
        "avoid uncontrolled drift on insufficient approach fuel");
    ship->set_fuel(260);
    auto& ai = game.civilians();
    const auto decision = ai.activity(id);
    expect(decision && decision->mandatory && decision->need == CrewNeed::Fuel, "critical fuel before first order");
    expect(!ai.delivery_order(1), "no automatic delivery while in need of emergency fuel");
    bool docked = false;
    for (int i = 0; i < 240 * int(travel::ticks_per_second); ++i) {
        game.step();
        docked |= ship->docked();
        if (docked && !ship->docked() && ship->fuel_mass > 260) break;
    }
    expect(docked && !ship->docked() && ship->fuel_mass > 260 && !ai.activity(id)->mandatory,
        "crew reaches a real station for emergency fuel and vacates its berth");
}

void service_before_work() {
    auto game = scene(WorkPolicy::Dispatch, 1, 1);
    const auto& home = game.outposts().front();
    const auto id = home.ships.front();
    auto& ai = game.civilians();
    auto* ship = WorldGeometryFixture::find_ship_for_setup(game.world(), id);
    ship->hit_points = 10;
    const auto controller = ai.inspect(id)->permit;
    bool docked = false;
    bool servicing = false;
    for (int i = 0; i < 240 * int(travel::ticks_per_second); ++i) {
        game.step();
        const auto activity = ai.activity(id);
        servicing |= activity && activity->maintenance && activity->need == CrewNeed::Repair;
        docked |= ship->docked();
        if (docked && !ship->docked() && ship->hit_points == ship->maximum_hit_points) break;
    }
    expect(servicing && docked && !ship->docked() && ship->hit_points == ship->maximum_hit_points,
        "repair before any job and leave the working dock");
    expect(ai.assign(id, {11, agents::Role::Scout, 0, {home.beacon}}, home.beacon), "first job");
    for (int i = 0; i < 240 && !ai.complete(id); ++i) game.step();
    expect(ai.complete(id) && ai.assign(id, {12, agents::Role::Scout, 0, {home.beacon}}, home.beacon),
        "another job on the same actor");
    expect(ai.inspect(id)->permit == controller && !ai.activity(id)->log.empty(), "preserve permit and history");
}

} // namespace

int main() {
    return graph_tests::run([] {
        work_market(WorkPolicy::Uncrewed, WorkSource::None, true);
        work_market(WorkPolicy::Dispatch, WorkSource::Dispatcher, true);
        work_market(WorkPolicy::Contracts, WorkSource::Contract, true);
        work_market(WorkPolicy::Contracts, WorkSource::None, false);
        work_market(WorkPolicy::Initiative, WorkSource::Shortage, false);
        critical_fuel_before_work();
        service_before_work();
        after_delivery();
        admission_after_delivery();
        demand_after_delivery();
        alternate_parking();
    });
}
