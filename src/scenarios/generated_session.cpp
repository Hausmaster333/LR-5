#include "scenarios/generated_session.hpp"
#include "scenarios/frontier_models.hpp"

std::unique_ptr<sim::Frontier> scenarios::generated_session(std::uint64_t seed) {
    sim::UniversePlan plan;
    plan.seed = seed;
    plan.belt_probability = 0.75;
    plan.galaxies.push_back({1, "Лира", sim::Vec2{}, {sim::GalaxyShape::Disk, 100, 1}, 0, 100});
    plan.galaxies.push_back({2, "Киль", sim::Vec2{600, 240}, {sim::GalaxyShape::Disk, 80, 1}, 100, 64});
    sim::SettlementPlan settings;
    settings.start = sim::FleetStart::Autonomous;
    settings.pilot = true;
    settings.models = frontier_models(8, true);
    settings.dock_only_interval = 3;
    settings.export_reserve = 8;
    settings.settlements = 40;
    settings.exporters = 6;
    settings.colonies = {{100, 26, 4, 2}};
    settings.local_neighbors = 3;
    settings.local_ports = 3;
    settings.warp_disturbances = true;
    settings.corridor_speed_ly_s = 24;
    settings.demand = 24;
    settings.fleet = 1000;
    settings.service_fuel = 120000;
    settings.service_repairs = 500;
    settings.work_policy = [](std::uint32_t id) {
        constexpr sim::WorkPolicy policies[]{sim::WorkPolicy::Dispatch, sim::WorkPolicy::Contracts,
            sim::WorkPolicy::Initiative};
        return policies[id % std::size(policies)];
    };
    settings.reach_ly = 200;
    settings.replenishment_seconds = 60;
    auto session = std::make_unique<sim::Frontier>(plan, settings);
    session->world().automatic_storms(true);
    return session;
}
