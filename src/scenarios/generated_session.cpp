#include "scenarios/generated_session.hpp"

std::unique_ptr<sim::Frontier> scenarios::generated_session(std::uint64_t seed) {
    sim::UniversePlan plan;
    plan.seed = seed;
    plan.galaxies.push_back({1, "Лира", sim::Vec2{}, {sim::GalaxyShape::Disk, 100, 1}, 0, 100});
    plan.galaxies.push_back({2, "Киль", sim::Vec2{600, 240}, {sim::GalaxyShape::Disk, 80, 1}, 100, 64});
    sim::SettlementPlan settings;
    settings.start = sim::FleetStart::Autonomous;
    settings.pilot = true;
    settings.settlements = 20;
    settings.exporters = 4;
    settings.demand = 24;
    settings.fleet = 1000;
    settings.reach_ly = 160;
    settings.replenishment_seconds = 60;
    return std::make_unique<sim::Frontier>(plan, settings);
}
