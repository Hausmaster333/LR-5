#include "model_fixture.hpp"
#include "world_geometry_fixture.hpp"
#include "scenarios/lr5.hpp"
#include "gate_fixture.hpp"
#include <iostream>
#include <scenarios/strategy.hpp>
#include <stdexcept>

namespace {
void require(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}
} // namespace

void finish_service_and_dispatch(bool delivered) {
    auto scene = scenarios::make_lr5();
    auto catalog = scene.catalog->snapshot();
    const auto designs = catalog->matching<scenarios::CivilianModelRole>();
    const auto hauler = std::ranges::find_if(designs, [&](const auto& model) {
        return *catalog->try_get<scenarios::CivilianModelRole>(model) == scenarios::CivilianModelRole::Hauler;
    });
    require(hauler != designs.end(), "missing freighter");
    const auto variant = model_fixture::service_variant(*catalog, *hauler, 1e6, 2);
    scene.catalog = catalog;
    GateFixture f(std::move(scene));
    auto& world = f.world;
    const auto id = world.spawn_model(scenarios::circular_placement(world, variant, f.systems[0].system_id, 2.5e9, 0));
    auto& courier = *sim::WorldGeometryFixture::find_ship_for_setup(world, id);
    world.set_ship_faction(id, 1);
    sim::AgentSimulation controller(world);
    controller.configure_strategy(1);
    const auto start = f.systems[0].beacon_id;
    const auto service_beacon = f.systems[1].beacon_id;
    const auto destination = f.systems[2].beacon_id;
    for (auto point : {start, service_beacon, destination})
        require(controller.add_depot(point, 4, 8, 2), "F2 depots");
    const auto step = [&] {
        controller.tick(world.tick());
        f.step();
    };
    const auto old = controller.submit_delivery(id, start, destination, 1);
    step();
    require(controller.delivery_order(old)->status == sim::DeliveryStatus::Reserved, "F2 initial reserve");
    if (delivered) {
        for (unsigned i = 0; i < 8000 && controller.delivery_order(old)->status != sim::DeliveryStatus::Delivered; ++i)
            step();
    } else {
        require(controller.cancel_delivery(old) != 0, "F2 cancel reserved");
        step();
    }
    const auto final_old = delivered ? sim::DeliveryStatus::Delivered : sim::DeliveryStatus::Cancelled;
    require(controller.delivery_order(old)->status == final_old, "F2 prior receipt is terminal");
    for (unsigned i = 0; i < 1500 && courier.warp_drive.active(); ++i)
        step();
    // Подготовка аварии: к моменту падения запаса борт уже выровнял
    // скорость у своей навигационной точки, а не пытается тормозить на резерве.
    courier.body.velocity = world.find_beacon(delivered ? destination : start)->body.velocity;
    courier.set_fuel(10);
    const auto stock = controller.depots().at(start).stock;
    const auto unavailable = controller.submit_delivery(id, service_beacon, start, 1);
    for (unsigned i = 0; i < 12; ++i)
        step();
    require(controller.delivery_order(unavailable)->status == sim::DeliveryStatus::Denied &&
                controller.depots().at(start).reserved_in == 0 && !courier.warp_drive.active() &&
                courier.fuel_mass == 10,
            "F2 no speculative cargo lease while service unavailable");
    auto &station = sim::WorldGeometryFixture::station_for_setup(world, scenarios::lr5_solar_station);
    const auto &beacon = *world.find_beacon(service_beacon);
    sim::WorldGeometryFixture::set_beacon_exit_radius(world, service_beacon, 350);
    const double sign = delivered ? -1.0 : 1.0;
    station.current_system_id = f.systems[1].system_id;
    sim::WorldGeometryFixture::set_station_orbit_parent(world, station.id, beacon.parent_body_id);
    station.body.position = station.previous_position = beacon.body.position + sim::Vec2{sign * 630, 0};
    station.body.velocity = beacon.body.velocity;
    station.body.angle = station.body.angular_velocity = 0;
    station.center_of_mass_offset = {};
    station.stationkeeping_enabled = false;
    station.colliders.clear();
    auto port = station.ports.front();
    port.local_position = {};
    port.outward_normal = {-sign, 0};
    port.maximum_ship_length = courier.length + 20;
    port.dock_class = sim::DockClass::Heavy;
    port.corridor_half_width = courier.bounding_radius + 100;
    port.occupied_ship.reset();
    station.ports = {port};
    constexpr std::uint64_t fuel_stock = 400;
    require(controller.add_service({station.id, service_beacon, fuel_stock, 0}), "F2 actual service registered");
    bool flew = false;
    std::optional<double> fuel_before_service;
    for (unsigned i = 0; i < 12000 && !fuel_before_service; ++i) {
        const auto previous_fuel = courier.fuel_mass;
        step();
        if (courier.fuel_mass > previous_fuel) fuel_before_service = previous_fuel;
        flew = flew || courier.warp_drive.execution.state == sim::WarpState::Transit;
    }
    if (!courier.docked() || !fuel_before_service)
        std::cerr << "F2 fixture delivered=" << delivered << " fuel=" << courier.fuel_mass
                  << " pos delta=" << (courier.body.position - station.body.position).length()
                  << " tick=" << world.tick() << " flew=" << flew << " scene=" << courier.current_system_id
                  << " port=" << station.current_system_id << '\n';
    require(flew && courier.docked() && fuel_before_service && *fuel_before_service > 0 && *fuel_before_service < 10 &&
                courier.fuel_mass == *fuel_before_service + fuel_stock &&
                controller.delivery_order(old)->status == final_old && controller.depots().at(start).stock == stock &&
                controller.depots().at(start).reserved_in == 0,
            "F2 physical berth and one refuel without reviving prior freight");
    const auto refuelled = courier.fuel_mass;
    for (unsigned i = 0; i < 100; ++i)
        step();
    require(courier.fuel_mass == refuelled && controller.can_dispatch(id), "F2 service releases ship and cannot debit twice");
    const auto next = controller.submit_delivery(id, service_beacon, start, 1);
    step();
    const auto next_status = controller.delivery_order(next)->status;
    const bool loaded = next_status == sim::DeliveryStatus::InCargo;
    if (next_status != sim::DeliveryStatus::Reserved && !loaded)
        std::cerr << "F2 subsequent dispatch status=" << static_cast<int>(next_status)
                  << ": " << controller.delivery_order(next)->reason << '\n';
    require((next_status == sim::DeliveryStatus::Reserved || loaded) &&
                controller.depots().at(service_beacon).stock == (loaded ? 3U : 4U) &&
                controller.depots().at(service_beacon).reserved_out == (loaded ? 0U : 1U) &&
                controller.depots().at(start).reserved_in == 1 &&
                controller.delivery_order(old)->status == final_old,
            "F2 dispatch is usable after service");
    std::cout << "F2 prior=" << (delivered ? "Delivered" : "Cancelled")
              << " real_refuel=" << fuel_stock << " destination_reserved=1\n";
}

int main() {
    finish_service_and_dispatch(false);
    finish_service_and_dispatch(true);
}
