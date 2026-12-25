#pragma once

#include <chrono>
#include <functional>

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

enum class FleetStart {
    Parked,
    Autonomous
};

struct ColonyPlan {
    std::uint32_t origin_key{};
    std::size_t settlements{};
    std::size_t exporters{};
    std::size_t corridors{1};
};

struct SettlementPlan {
    std::uint32_t home_key{};
    std::size_t settlements{1};
    double reach_ly{50};
    std::optional<std::size_t> fleet;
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
    FrontierModels models{};
    bool record_history{true};
    std::vector<ColonyPlan> colonies;
    std::size_t local_neighbors{};
    double corridor_speed_ly_s{1};
    std::size_t dock_only_interval{};
    std::uint32_t export_reserve{};
    bool warp_disturbances{};
    // Выбор для конкретного экземпляра при вводе во флот.
    std::function<WorkPolicy(std::uint32_t)> work_policy{};
    std::uint64_t service_fuel{};
    std::uint64_t service_repairs{};
    std::size_t local_ports{}; // Предел дополнительных узлов у тел и в поясах.
};

struct Outpost {
    std::uint32_t system{};
    std::uint32_t beacon{};
    std::uint32_t station{};
    factions::FactionId owner{};
    std::vector<std::uint32_t> ships;
    bool exporter{};
    std::uint32_t depot{};
    std::optional<std::size_t> site{};
};

enum class StationControl {
    Passive,
    Automatic,
    Agent
};

struct StationDecision {
    travel::Tick tick{};
    std::uint64_t requested{};
    bool mine{};
    bool offer{};

    bool active() const noexcept { return requested || mine || offer; }
};

// Управление снабжением живёт на носителе. Склад и резерв остаются в едином реестре.
struct StationController {
    using SnapshotStorage = void;

    StationControl mode{};
    std::uint32_t depot{};
    bool extraction{};
    std::uint32_t export_reserve{};
    double extraction_progress{};
    StationDecision decision;
    std::vector<StationDecision> history;
};

struct ActivityStats {
    std::uint64_t surveyed{};
    std::uint64_t mined{};
    std::uint64_t mobile_mined{};
    std::size_t explored_systems{};
    std::uint64_t consumed{};
    std::uint64_t delivered{};
    std::uint64_t rejected{};
    std::uint64_t dock_deliveries{};
    std::uint64_t terminal_deliveries{};
    std::uint64_t in_cargo{};
    std::size_t active_orders{};
};

class Frontier {
    private:
        struct InitialState;
        static InitialState prepare(const UniversePlan& plan, const SettlementPlan& settings);
        Frontier(InitialState state, const SettlementPlan& settings);
        bool local_industry{};
        std::function<WorkPolicy(std::uint32_t)> work_policy;
        WorkPolicy posting(std::uint32_t ship) const;
        struct Demand {
            std::uint64_t amount;
            bool published;
        };
        struct Offer {
            const Outpost* port;
            std::uint64_t supply;
            DeliveryPurpose purpose;
        };
        Vec2 market_position(std::uint32_t system) const;
        bool take_offer(std::uint32_t ship, const Outpost& origin, Offer& offer,
                        std::map<std::uint32_t, Demand>& demand);
        bool position_idle(std::uint32_t ship, const Outpost& port, const Outpost* demand);
        std::map<factions::FactionId, std::map<std::size_t, Deposit>> reports;
        std::set<std::uint32_t> surveyed_nodes;
        std::set<std::uint32_t> charted_systems;
        struct ScoutTrip {
            std::uint32_t home_beacon;
            std::vector<std::uint32_t> path;
        };
        std::map<std::uint32_t, ScoutTrip> trips;
        bool explore_frontier(std::uint32_t id, const Outpost* port);
        std::map<std::uint32_t, std::vector<std::size_t>> local_deposits;
        std::map<std::uint32_t, std::map<std::size_t, Deposit>> observations;
        std::vector<Outpost> settlements;
        std::map<std::uint32_t, SystemOrigin> sources;
        Simulation simulation;
        AgentSimulation agents;
        ActivityStats activity;
        std::vector<std::uint64_t> pending_orders;
        std::uint64_t last_order{};
        factions::FactionId fleet_owner{};
        std::size_t scout_quota{};
        void refresh_fleet();
        std::vector<std::uint32_t> scouts;
        std::vector<std::uint32_t> carriers;
        travel::Tick consumption_period{};
        std::uint32_t task_sequence{};
        const Outpost* nearby_port(std::uint32_t ship) const;
        void organize();
        void produce(const Outpost& port, StationController& controller);
        void plan_stations(const std::map<std::uint32_t, std::uint64_t>& incoming,
                           const std::map<std::uint32_t, std::uint64_t>& outgoing);
        void collect_orders();
        void explore(const std::set<std::uint32_t>& queued);

    public:
        static constexpr worldgen::FreeWarpProfile survey_drive{60, 5, 2000};

        Frontier(const UniversePlan& plan, const SettlementPlan& settings);
        Simulation& world() noexcept { return simulation; }
        AgentSimulation& civilians() noexcept { return agents; }
        const auto& outposts() const noexcept { return settlements; }
        const StationController* station_controller(std::uint32_t station) const;
        bool set_station_control(std::uint32_t station, StationControl mode);
        double terminal_range(std::uint32_t station) const;
        const auto& origins() const noexcept { return sources; }

        const ActivityStats& stats() const noexcept { return activity; }
        void step(const ControlState& controls = {},
                  std::chrono::steady_clock::time_point* physics_start = nullptr);
        const std::map<std::size_t, Deposit>& discoveries(factions::FactionId owner) const;
        std::vector<std::size_t> survey(std::uint32_t ship);
        std::vector<std::size_t> known_deposits(std::uint32_t ship) const;
        std::optional<Deposit> observation(std::uint32_t ship, std::size_t deposit) const;
        bool extract(std::uint32_t ship, std::size_t deposit, std::uint64_t lots);
        std::uint64_t request_supply(std::uint32_t ship, std::uint32_t destination_depot);
};

} // namespace sim
