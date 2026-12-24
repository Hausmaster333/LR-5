// Standalone probes for LR-5 44adc4b, outside the application build.
#include "sim/Simulation.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
void parallel_edges(double first, double second) {
    sim::RouteGraph graph;
    graph.add_node({1, 11});
    graph.add_node({2, 22});
    for (double duration : {first, second}) {
        sim::RouteEdge edge;
        edge.from_node_id = 1;
        edge.to_node_id = 2;
        edge.estimated_time = duration;
        graph.add_edge(edge);
    }
    const auto paths = sim::RoutePlanner{}.find_routes(graph, 1, 2, sim::RouteCostMode::Fast, 2);
    std::cout << "input=" << first << "," << second << " returned=" << paths.size();
    for (const auto& path : paths) std::cout << " cost=" << path.total_cost;
    std::cout << '\n';
}

void orbit(int hz) {
    sim::Simulation world(42);
    if (world.active_spacecraft().docked()) {
        const auto result = world.try_toggle_docking();
        if (!result.success || result.docked) throw std::runtime_error("undock");
    }
    world.asteroids().clear();
    world.toggle_stationkeeping(world.solar_station().id);
    auto& ship = world.active_spacecraft();
    constexpr double radius = 60.0e6;
    const auto origin = [&] { return world.gravity_sources_value()[0].position; };
    ship.body.position = origin() + sim::Vec2{radius, 0.0};
    ship.previous_position = ship.body.position;
    ship.body.velocity = world.circular_orbit_velocity_at(ship.body.position);
    ship.body.angle = ship.body.angular_velocity = 0.0;
    constexpr int seconds = 300;
    double max_error = 0;
    for (int step = 1; step <= hz * seconds; ++step) {
        world.step(1.0 / hz, {});
        if (step % hz == 0) {
            const double r = (ship.body.position - origin()).length();
            if (!std::isfinite(r) || !ship.alive()) throw std::runtime_error("invalid orbit");
            max_error = std::max(max_error, std::abs(r - radius));
        }
    }
    const auto relative = ship.body.position - origin();
    std::cout << hz << ',' << hz * seconds << ',' << max_error << ','
              << relative.x << ',' << relative.y << ',' << world.time() - seconds << '\n';
}
}

int main() {
    std::cout << std::setprecision(16);
    parallel_edges(50, 10);
    parallel_edges(10, 50);
    std::cout << "hz,steps,max_radial_deviation_m,x_m,y_m,clock_error_s\n";
    for (int hz : {20, 30, 60, 120, 240}) orbit(hz);
}
