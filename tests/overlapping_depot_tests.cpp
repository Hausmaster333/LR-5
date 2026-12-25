#include "model_fixture.hpp"
#include "world_geometry_fixture.hpp"
#include "support/test_world.hpp"
#include "gate_fixture.hpp"
#include <iostream>
#include <support/strategy.hpp>
#include <stdexcept>

namespace {
void require(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}
} // namespace

static void reject_false_source_presence() {
    for (bool foreign : {false, true}) {
        sim::Simulation world(model_fixture::service_scene(fixtures::port_world(true), fixtures::scout_ship, 0, 2), 871);
        sim::AgentSimulation controller(world);
        const auto &beacons = fixtures::require_home_system(world).navigation_beacons;
        const auto source = std::ranges::find(beacons, "Source: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
        const auto target = std::ranges::find(beacons, "Via: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
        require(source != beacons.end() && target != beacons.end(), "F3 source fixture");
        auto &ship = *sim::WorldGeometryFixture::find_ship_for_setup(world, world.spacecrafts().at(1).id);
        if (ship.docked())
            world.try_toggle_docking_for_ship(ship.id);
        world.set_ship_faction(ship.id, 1);
        controller.configure_strategy(1);
        require(controller.add_depot({source->id, source->id}, 4, 8, 2) && controller.add_depot({target->id, target->id}, 0, 8, 2), "F3 depots");
        ship.body.position = ship.previous_position =
            source->body.position + (foreign ? sim::Vec2{} : sim::Vec2{0, 15 * source->activation_radius});
        if (foreign)
            ship.current_system_id = world.universe().galaxies.back().star_systems.back().id;
        const auto order = controller.submit_delivery(ship.id, source->id, target->id, 1);
        controller.tick(0);
        require(controller.delivery_order(order)->status == sim::DeliveryStatus::Denied &&
                    controller.depots().at(source->id).stock == 4 &&
                    controller.depots().at(source->id).reserved_out == 0 &&
                    controller.depots().at(target->id).reserved_in == 0,
                "F3 out-of-zone or coincident foreign coordinates are not warehouse access");
    }
}

static void ordinary_deadhead() {
    for (bool blocked : {false, true}) {
        GateFixture f;
        const auto id = f.world.spawn_model(fixtures::circular_placement(f.world,
            fixtures::civilian_design(f.world, fixtures::CivilianModelRole::Hauler), f.systems[1].system_id, 2.5e9, 0));
        auto &ship = *sim::WorldGeometryFixture::find_ship_for_setup(f.world, id);
        const auto start = f.systems[1].beacon_id;
        const auto source = f.systems[0].beacon_id;
        const auto target = f.systems[2].beacon_id;
        f.world.set_ship_faction(id, 1);
        sim::AgentSimulation controller(f.world);
        controller.configure_strategy(1);
        require(controller.add_depot({source, source}, 4, 8, 2) && controller.add_depot({target, target}, 0, 8, 2), "F3 deadhead depots");
        if (blocked) {
            const auto node = f.world.route_graph().find_node_by_beacon(start)->id;
            for (auto edge : f.world.route_graph().outgoing_edges(node))
                require(f.world.set_warp_edge_status(edge, false, false), "F3 blocked departure");
        }
        const auto order = controller.submit_delivery(id, source, target, 1);
        controller.tick(f.world.tick());
        std::cerr << "F3 deadhead blocked=" << blocked
                  << " status=" << static_cast<int>(controller.delivery_order(order)->status)
                  << " reason=" << controller.delivery_order(order)->reason << '\n';
        require(controller.delivery_order(order)->status ==
                    (blocked ? sim::DeliveryStatus::Denied : sim::DeliveryStatus::Reserved) &&
                    controller.depots().at(source).stock == 4 &&
                    controller.depots().at(source).reserved_out == (blocked ? 0U : 1U),
                "F3 usual permission and closed route preserve physical loading");
        if (blocked)
            continue;
        for (unsigned i = 0; i < 1500 && !ship.warp_drive.active(); ++i) {
            f.step();
            controller.tick(f.world.tick());
        }
        require(ship.warp_drive.active() && ship.warp_drive.execution.route.beacon_ids.front() == start &&
                    ship.warp_drive.execution.route.beacon_ids.back() == source &&
                    controller.delivery_order(order)->status == sim::DeliveryStatus::Reserved,
                "F3 normal approach is an actual empty leg from the accessible beacon");
    }
}

int main() {
    reject_false_source_presence();
    ordinary_deadhead();
    for (bool overlap : {false, true}) {
        sim::Simulation restricted(model_fixture::service_scene(fixtures::port_world(), fixtures::scout_ship, 0, 2), 871);
        sim::AgentSimulation controller(restricted);
        const auto &beacons = fixtures::require_home_system(restricted).navigation_beacons;
        const auto origin = std::ranges::find(beacons, "Source: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
        const auto end = std::ranges::find(beacons, "Via: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
        require(origin != beacons.end() && end != beacons.end(), "station fixture points");
        const auto station = fixtures::require_home_station(restricted).id;
        const auto npc = restricted.spacecrafts().at(1).id;
        auto *carrier = sim::WorldGeometryFixture::find_ship_for_setup(restricted, npc);
        if (carrier->docked())
            restricted.try_toggle_docking_for_ship(npc);
        carrier->body.position = carrier->previous_position = origin->body.position;
        carrier->body.velocity = origin->body.velocity;
        sim::WorldGeometryFixture::prepare_terminal(restricted, station, npc, origin->id);
        restricted.set_ship_faction(npc, 1);
        controller.configure_strategy(1);
        require(controller.add_depot({origin->id, origin->id, station}, 4, 8, 2) && controller.add_depot({end->id, end->id}, 0, 8, 4), "depots");

        auto other = std::ranges::find(beacons, "Bridge: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
        require(other != beacons.end(), "Bridge");
        carrier->body.position = carrier->previous_position = origin->body.position + sim::Vec2{100, 0};
        require((carrier->body.position - origin->body.position).length() < origin->activation_radius, "in range");
        if (overlap)
            sim::WorldGeometryFixture::set_beacon_position(restricted, other->id, carrier->body.position);
        auto node = restricted.route_graph().find_node_by_beacon(other->id)->id;
        const auto blocked = restricted.route_graph().outgoing_edges(node);
        for (auto edge : blocked)
            restricted.set_warp_edge_status(edge, false, false);
        sim::HierarchicalNavigation nav;
        const auto direct = restricted.preview_hierarchical_for_ship(npc, origin->id, end->id, nav);
        const auto id = controller.submit_delivery(npc, origin->id, end->id, 1);
        controller.tick(0);
        const auto order = controller.delivery_order(id);
        require(order->status == sim::DeliveryStatus::Reserved, "F3 source inside its actual zone must be used");
        for (unsigned tick = 0; tick < 20'000 && order->status != sim::DeliveryStatus::Delivered; ++tick) {
            controller.tick(restricted.tick());
            restricted.step(sim::constants::fixed_time_step, {});
            if (carrier->warp_drive.active()) {
                require(!carrier->warp_drive.execution.route.beacon_ids.empty() &&
                            carrier->warp_drive.execution.route.beacon_ids.front() != other->id,
                        "F3 no fictional Bridge leg");
            }
        }
        require(order->status == sim::DeliveryStatus::Delivered && controller.depots().at(origin->id).stock == 3 &&
                    controller.depots().at(end->id).stock == 1,
                "F3 one real delivery and cargo transfer");
        std::cout << "overlap=" << overlap << " direct=" << direct.success
                  << " delivered=" << (order->status == sim::DeliveryStatus::Delivered) << " reason=" << order->reason
                  << '\n';
    }
}
