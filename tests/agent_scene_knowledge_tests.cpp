#include "world_geometry_fixture.hpp"
#include "scenarios/lr5.hpp"
#include <iostream>
#include <scenarios/strategy.hpp>
#include <stdexcept>

namespace sim {
struct AgentObservationTestAccess {
    static bool has_policy(const AgentSimulation &controller, std::uint32_t ship, graph::EdgeId edge) {
        return controller.missions.at(ship).knowledge.known_edge_policy.contains(edge.value);
    }
    static auto record(const AgentSimulation &controller, std::uint32_t ship) {
        return controller.runtime.agents().find(ship);
    }
};
} // namespace sim

namespace {
void require(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}
} // namespace

int main() {
    for (int i = 0; i < 3; ++i) {
        bool remote = i != 0;
        auto restricted = scenarios::make_lr5_simulation(871);
        sim::AgentSimulation controller(restricted);
        const auto &beacons = scenarios::require_lr5_solar_system(restricted).navigation_beacons;
        const auto origin = std::ranges::find(beacons, "Earth: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
        const auto end = std::ranges::find(beacons, "Mars: beacon 1", [](const auto& object) -> decltype(auto) { return (object.name); });
        require(origin != beacons.end() && end != beacons.end(), "station fixture points");
        const auto npc = restricted.spacecrafts().at(1).id;
        auto *carrier = sim::WorldGeometryFixture::find_ship_for_setup(restricted, npc);
        if (carrier->docked())
            restricted.try_toggle_docking_for_ship(npc);
        carrier->body.position = carrier->previous_position = origin->body.position;
        carrier->body.velocity = origin->body.velocity;

        auto node = restricted.route_graph().find_node_by_beacon(origin->id)->id;
        auto edge = *restricted.route_graph().outgoing_edges(node).begin();
        require(restricted.set_warp_edge_status(edge, false, false), "edge closed");
        if (remote)
            carrier->current_system_id = restricted.universe().galaxies.back().star_systems.back().id;
        if (i == 2)
            carrier->body.position.x += 2 * carrier->radar_range;
        require(controller.assign(npc, {2, agents::Role::Scout, 0, {origin->id}}, origin->id), "assign");
        controller.tick(1);
        const auto record = sim::AgentObservationTestAccess::record(controller, npc);
        const bool learned_locally = record->navigation.known(edge, 1, 360).last_status == agents::GateStatus::Closed;
        require(learned_locally == !remote,
                "F4 foreign scene must not supply a local gate notice");
        require(sim::AgentObservationTestAccess::has_policy(controller, npc, edge) == !remote,
                "F4 foreign local update must not publish the private right/risk pair");
        controller.tick(120);
        require(record->navigation.known(edge, 120, 360).last_status == agents::GateStatus::Closed,
                "F4 periodic publication remains available");
        require(restricted.set_warp_edge_status(edge, true, true), "F4 reopen previous ID");
        controller.tick(121);
        require((record->navigation.known(edge, 121, 360).last_status == agents::GateStatus::Open) == !remote,
                "F4 foreign opening must wait for publication");
        controller.tick(240);
        require(record->navigation.known(edge, 240, 360).last_status == agents::GateStatus::Open,
                "F4 reopen is learned at the next publication");
        std::cout << "remote=" << remote << " system=" << carrier->current_system_id << " offset=" << (i == 2)
                  << " edge=" << edge.value << " learned_closed="
                  << learned_locally << '\n';
    }
}
