#include "scenarios/lr5.hpp"
#include <scenarios/scaling.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
struct Outcome {
    std::uint32_t id;
    std::uint32_t system;
    sim::Vec2 position;
    sim::Vec2 velocity;
    double fuel;
    double energy;
    bool complete;
};

struct Result {
    std::vector<std::int64_t> tick_us;
    std::vector<Outcome> outcomes;
    std::uint64_t coast_steps;
    std::uint64_t selections;
    std::uint64_t wall_us;
};

Result run(unsigned seed, unsigned zones, bool scale, bool motion_only) {
    auto world = scenarios::make_lr5_simulation(seed);
    world.enable_isolated_coasting(scale);
    sim::AgentSimulation agents(world, scale ? sim::CivilianSchedule{24, true, true} : sim::CivilianSchedule{});
    const auto ships = sim::populate_scale_world(world, agents, zones, 8);
    Result result{};
    result.tick_us.reserve(240);
    const auto started = Clock::now();
    for (unsigned i = 0; i < 240; ++i) {
        const auto first = Clock::now();
        if (!motion_only) agents.tick(world.tick());
        world.step(sim::constants::fixed_time_step,{});
        result.tick_us.push_back(std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-first).count());
    }
    result.wall_us = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-started).count();
    result.coast_steps = world.coast_steps();
    result.selections = agents.stats().selected;
    for (const auto id : ships) {
        const auto* ship = world.find_spacecraft(id);
        result.outcomes.push_back({id, ship->current_system_id, ship->body.position, ship->body.velocity,
                                   ship->fuel_mass, ship->warp_energy_j, agents.complete(id)});
    }
    return result;
}

}

int main(int argc, char** argv) {
    const bool motion_only = argc == 2 && std::string_view(argv[1]) == "--motion-only";
    if (argc > 1 && !motion_only) {
        std::cerr << "usage: populated_world_benchmark [--motion-only]\n";
        return 1;
    }
    std::cout << "zones,ships,seed,rep,mode,wall_us,p50_tick_us,p95_tick_us,p99_tick_us,decision_entries,coast_steps,position_delta_m,speed_delta_m_per_s\n";
    const std::vector<unsigned> sizes = motion_only ? std::vector{32U, 128U, 512U} : std::vector{8U, 24U, 64U};
    for (const auto zones : sizes) {
        for (unsigned rep = 0; rep < 6; ++rep) {
            const auto seed = 539 + rep;
            auto x = run(seed, zones, rep % 2, motion_only);
            auto y = run(seed, zones, !(rep % 2), motion_only);
            if (rep % 2) std::swap(x,y);
            if (x.outcomes.size() != y.outcomes.size()) throw std::logic_error("outcome count");
            double distance = 0, speed = 0;
            for (std::size_t i = 0; i < x.outcomes.size(); ++i) {
                const auto& a = x.outcomes[i];
                const auto& b = y.outcomes[i];
                if (std::tie(a.id,a.system,a.fuel,a.energy,a.complete)
                    != std::tie(b.id,b.system,b.fuel,b.energy,b.complete) || (!motion_only && !a.complete)) {
                    throw std::logic_error("inconsistent result in populated world");
                }
                const auto position_error = (a.position-b.position).length();
                const auto velocity_error = (a.velocity-b.velocity).length();
                if (!std::isfinite(position_error) || !std::isfinite(velocity_error)) {
                    throw std::logic_error("nonfinite outcome");
                }
                distance = std::max(distance,position_error);
                speed = std::max(speed,velocity_error);
            }
            if (distance > 0.02 || speed > 1e-6) throw std::logic_error("motion tolerance exceeded");
            const bool wrong_schedule = motion_only ? (x.selections || y.selections) : y.selections >= x.selections;
            if (!y.coast_steps || wrong_schedule || x.coast_steps) {
                throw std::logic_error("benchmark did not exercise both model paths");
            }
            const auto print = [&](Result& r, const char* mode) {
                std::sort(r.tick_us.begin(),r.tick_us.end());
                std::cout << zones << ',' << r.outcomes.size() << ',' << seed << ',' << rep << ',' << mode << ',' << r.wall_us << ','
                          << r.tick_us[119] << ',' << r.tick_us[227] << ',' << r.tick_us[237] << ','
                          << r.selections << ',' << r.coast_steps << ',' << distance << ',' << speed << '\n';
            };
            print(x,"detailed");
            print(y,"scaled");
            std::cout.flush();
        }
    }
}
