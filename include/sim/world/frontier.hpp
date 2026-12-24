#pragma once

#include <chrono>

#include "sim/agents/agent_simulation.hpp"
#include "sim/simulation.hpp"
#include "sim/models/frontier_models.hpp"
#include "sim/world/universe_builder.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

namespace sim {

enum class Mineral {
    Ore,
    Ice
};

struct Deposit {
    std::uint32_t system{};
    std::uint32_t parent{};
    std::optional<std::size_t> region;
    Vec2 local_position;
    Mineral mineral{};
    std::uint64_t remaining{};
    double difficulty{};

    // Детализация наблюдения не создаёт независимых запасов.
    std::uint64_t sector_stock(std::size_t sector, std::size_t count) const {
        if (sector >= count) throw std::out_of_range("invalid deposit sector");
        return remaining / count + (sector < remaining % count);
    }
};

enum class FleetStart {
    Parked,
    Survey,
    Delivery,
    InTransit,
    Autonomous
};

struct SettlementPlan {
    std::uint32_t home_key{};
    std::size_t settlements{1};
    double reach_ly{50};
    std::optional<std::size_t> fleet;
    std::uint32_t cargo_capacity{8};
    std::uint32_t demand{8};
    double replenishment_seconds{120};
    factions::FactionId owner{1};
    factions::FactionId controller{1};
    std::set<std::uint32_t> isolated_keys;
    FleetStart start{FleetStart::Parked};
    travel::Tick scout_interval{24};
    bool build_gates{true};
    bool idle_scout_sleep{true};
    bool pilot{};
    std::size_t exporters{1};
    std::optional<FrontierModels> models{};
};

struct Outpost {
    std::uint32_t system{};
    std::uint32_t beacon{};
    std::uint32_t station{};
    factions::FactionId owner{};
    std::vector<std::uint32_t> ships;
    bool exporter{};
};

struct ActivityStats {
    std::uint64_t surveyed{};
    std::uint64_t mined{};
    std::uint64_t consumed{};
    std::uint64_t delivered{};
    std::uint64_t rejected{};
    std::uint64_t in_cargo{};
    std::size_t active_orders{};
};

class Frontier {
    private:
        struct InitialState;
        static InitialState prepare(const UniversePlan& plan, const SettlementPlan& settings);
        Frontier(InitialState state, const SettlementPlan& settings);
        std::vector<Deposit> deposits;
        std::map<std::uint32_t, std::vector<std::size_t>> local_deposits;
        std::map<std::uint32_t, std::map<std::size_t, Deposit>> observations;
        std::vector<Outpost> settlements;
        std::vector<std::uint64_t> orders;
        std::map<std::uint32_t, SystemOrigin> sources;
        Simulation simulation;
        AgentSimulation agents;
        ActivityStats activity;
        std::vector<std::uint64_t> pending_orders;
        std::uint64_t last_order{};
        std::vector<std::uint32_t> scouts;
        std::vector<std::uint32_t> carriers;
        travel::Tick consumption_period{};
        std::uint32_t task_sequence{};
        void organize();
        void collect_orders();
        void explore();

    public:
        Frontier(const UniversePlan& plan, const SettlementPlan& settings);
        Simulation& world() noexcept { return simulation; }
        AgentSimulation& civilians() noexcept { return agents; }
        const auto& outposts() const noexcept { return settlements; }
        const auto& initial_orders() const noexcept { return orders; }
        const auto& origins() const noexcept { return sources; }

        const ActivityStats& stats() const noexcept { return activity; }
        void step(const ControlState& controls = {},
                  std::chrono::steady_clock::time_point* physics_start = nullptr);
        std::vector<std::size_t> survey(std::uint32_t ship);
        std::vector<std::size_t> known_deposits(std::uint32_t ship) const;
        std::optional<Deposit> observation(std::uint32_t ship, std::size_t deposit) const;
        bool extract(std::uint32_t ship, std::size_t deposit, std::uint64_t lots);
        std::uint64_t request_supply(std::uint32_t ship, std::uint32_t destination_beacon);
};

} // namespace sim
