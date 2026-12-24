#include "world_geometry_fixture.hpp"
#include "scenarios/lr5.hpp"
#include <scenarios/scaling.hpp>

#include <stdexcept>

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

}

int main() {
    auto detailed = scenarios::make_lr5_simulation(871);
    auto aggregate = scenarios::make_lr5_simulation(871);
    aggregate.enable_isolated_coasting(true);
    sim::AgentSimulation oracle(detailed), indexed(aggregate, {24, true, true});
    const auto a = sim::populate_scale_world(detailed, oracle, 12);
    const auto b = sim::populate_scale_world(aggregate, indexed, 12);
    require(a == b, "fixture identity");
    auto step = [](sim::Simulation& world, sim::AgentSimulation& agents) {
        agents.tick(world.tick());
        world.step(sim::constants::fixed_time_step,{});
    };
    for (int i = 0; i < 300; ++i) {
        step(detailed, oracle);
        step(aggregate, indexed);
    }
    require(aggregate.coast_steps() > 3500 && indexed.stats().selected < oracle.stats().selected / 3,
            "sparse world actually uses distinct motion and scheduling paths");
    for (const auto id : a) {
        const auto* lhs = detailed.find_spacecraft(id);
        const auto* rhs = aggregate.find_spacecraft(id);
        require(oracle.complete(id) && indexed.complete(id) && lhs->current_system_id == rhs->current_system_id,
            "same mission outcome and owner scene");
        require((lhs->body.position - rhs->body.position).length() < 0.02 &&
            (lhs->body.velocity - rhs->body.velocity).length() < 1e-6 &&
            lhs->fuel_mass == rhs->fuel_mass && lhs->warp_energy_j == rhs->warp_energy_j,
            "aggregate tolerance or resource invariant violated");
    }
    const auto first = b.front();
    const std::uint32_t scene = aggregate.find_spacecraft(first)->current_system_id;
    require(indexed.request_control(first, agents::Controller::Player), "handoff command");
    step(aggregate, indexed);
    require(!aggregate.coasting(first) && indexed.inspect(first)->permit.owner == agents::Controller::Player,
            "sleeping actor and motion wake on control boundary");
    require(indexed.request_control(first, agents::Controller::Agent), "return handoff");
    step(aggregate, indexed);
    require(aggregate.coasting(first), "safe isolated coast resumes");
    const auto model = *aggregate.model_of(first);
    const auto collision_candidate = aggregate.spawn_model(scenarios::circular_placement(aggregate, model, scene, 2.5e9, 1.0));
    step(aggregate, indexed);
    require(!aggregate.coasting(first) && !aggregate.coasting(collision_candidate),
            "second local body promotes both before any interaction");
    sim::WorldGeometryFixture::find_ship_for_setup(detailed, first)->hit_points = 0;
    sim::WorldGeometryFixture::find_ship_for_setup(aggregate, first)->hit_points = 0;
    step(detailed, oracle);
    step(aggregate, indexed);
    require(!oracle.inspect(first) && !indexed.inspect(first), "dead mission removed without invalid lookup");
    for (const auto id : b) require(aggregate.find_spacecraft(id)->id == id,
        "reallocation keeps prior ID mappings valid");
    const auto retro = b[1];
    sim::WorldGeometryFixture::find_ship_for_setup(aggregate, retro)->body.velocity *= -1;
    step(aggregate, indexed);
    require(aggregate.coasting(retro), "retrograde circular orbit remains valid");
    const auto radial = b[2];
    auto* body = sim::WorldGeometryFixture::find_ship_for_setup(aggregate, radial);
    body->body.velocity += body->body.position.normalized();
    step(aggregate, indexed);
    require(!aggregate.coasting(radial), "actual radial motion uses detailed fallback");
    const auto size = aggregate.spacecrafts().size();
    try {
        aggregate.spawn_model(scenarios::circular_placement(aggregate, model, scene, 0, 0));
        require(false, "radius validation");
    } catch (const std::invalid_argument&) {
        require(aggregate.spacecrafts().size() == size && aggregate.find_spacecraft(collision_candidate),
                "invalid scenario insert preserves index");
    }
}
