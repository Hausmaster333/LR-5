#pragma once

#include "sim/agents/wake_index.hpp"

#include <agents/runtime.hpp>
#include <agents/approach.hpp>
#include <agents/station_service.hpp>
#include <sim/simulation.hpp>
#include <sim/navigation/hierarchical_navigation.hpp>
#include <sim/agents/logistics.hpp>

#include <deque>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

namespace sim {

struct CivilianTask {
    std::uint32_t id;
    agents::Role role;
    std::uint32_t pickup;
    std::vector<std::uint32_t> objectives;
    std::optional<worldgen::HybridProfile> free_warp{};
    bool use_a_star{};
};

struct CivilianService {
    std::uint32_t station;
    std::uint32_t beacon;
    std::uint64_t fuel;
    std::uint64_t repairs;
};

struct CivilianAgentView {
    agents::Role role;
    agents::ControlPermit permit;
    std::optional<std::uint32_t> goal;
};

enum class CancellationStatus {
    Queued,
    Applied,
    Denied
};

struct CancellationReceipt {
    std::uint64_t order;
    CancellationStatus status{CancellationStatus::Queued};
    std::string reason;
};

struct CivilianInspection {
    std::uint32_t ship;
    agents::Role role;
    std::uint32_t task;
    std::optional<std::uint32_t> goal;
    agents::Controller owner;
    agents::PlanProgress progress;
    agents::GoalStatus goal_status;
    std::optional<search::SearchStatus> last_plan;
    std::optional<agents::ActionKind> action;
    std::size_t contacts;
    std::size_t surveyed;
    WarpIssue refusal;
    agents::ObservationStatus observation = agents::ObservationStatus::Valid;

    bool operator==(const CivilianInspection&) const = default;
};

struct CivilianLogEntry {
    std::uint64_t tick;
    CivilianInspection state;

    bool operator==(const CivilianLogEntry&) const = default;
};

enum class CivilianDetail {
    Detailed,
    Aggregate,
    EventDriven
};

struct CivilianSchedule {
    // Ноль сохраняет исходную частоту для сравнительных прогонов.
    travel::Tick aggregate_interval{};
    bool transit_sleep{};
    bool indexed_wake{};
};

struct CivilianScheduleStats {
    std::uint64_t detailed{};
    std::uint64_t aggregate{};
    std::uint64_t deferred{};
    std::uint64_t selected{};
};

// Отдельный управляющий слой над существующей симуляцией; не владеет физикой.
class AgentSimulation final : private agents::AgentDomain {
    friend struct AgentObservationTestAccess;
    friend struct AgentRouteTestAccess;
    friend struct AgentPhaseTestAccess;
    friend struct AgentReceiptTestAccess;
    friend struct AgentAssignmentTestAccess;
    private:
        struct ServiceNotice {
            std::pair<bool, bool> available;
            std::uint64_t observed_at;
        };

        struct WorkReadiness {
            std::vector<std::uint32_t> reachable_points;
            std::vector<std::uint32_t> present_points;
            std::uint64_t fuel;
            std::uint64_t energy;
            std::uint64_t integrity;
            bool engines;

            bool operator==(const WorkReadiness&) const = default;
        };

        struct Mission {
            CivilianTask task;
            std::optional<WorkReadiness> readiness;
            std::optional<std::uint64_t> published_topology;
            std::optional<std::uint64_t> delivery;
            std::optional<Route> strategy_route;
            std::optional<bool> logistics_access;
            std::uint32_t route_anchor{};
            bool loaded{};
            bool work_retired{};
            std::optional<std::uint64_t> retired_travel;
            std::vector<std::uint32_t> visited;
            std::vector<agents::Contact> contacts;
            agents::ObservationStatus observation = agents::ObservationStatus::Valid;
            std::vector<std::uint32_t> blocked_objectives;
            std::map<std::uint32_t, ServiceNotice> known_services;
            std::map<std::uint32_t, std::pair<bool, double>> known_edge_policy;
            std::uint64_t revision{1};
            std::optional<agents::IssuedAction> pending;
            std::uint64_t service_ticket{};
            std::uint32_t reserved_station{};
            std::size_t next_leg{};
            std::uint32_t leg_destination{};
            std::optional<std::uint64_t> approach_started;
            double best_approach{};
            double best_approach_speed{};
            std::uint64_t last_progress{};
            std::map<std::uint32_t, std::uint64_t> denied_access;
            bool deferred_navigation{};
            bool route_cost_changed{};
            std::optional<std::pair<std::size_t, std::uint64_t>> route_repair_attempt;
            WarpIssue refusal{WarpIssue::None};
            std::optional<std::uint64_t> observed_controller_epoch;
            std::optional<CivilianDetail> last_detail;
        };

        struct PlayerCommand {
            agents::ControlPermit permit;
            std::optional<Route> travel;
        };

        Simulation& simulation;
        const std::uint64_t bound_session;
        bool current_session() const noexcept { return simulation.session_generation() == bound_session; }
        void require_current_session() const;
        LogisticsLedger logistics;
        HierarchicalNavigation strategic_navigation;
        std::optional<factions::FactionId> strategy_permission;
        std::uint64_t strategy_epoch{};
        struct StrategyIntent {
            std::uint64_t id;
            std::optional<agents::ControlPermit> permit;
            std::uint64_t epoch;
        };

        struct CancellationIntent {
            std::uint64_t id;
            std::optional<factions::FactionId> authority;
            std::optional<agents::ControlPermit> permit;
            std::uint64_t epoch;
        };

        std::deque<StrategyIntent> strategy_queue;
        std::deque<CancellationIntent> cancellation_queue;
        std::map<std::uint64_t, CancellationReceipt> cancellation_receipts;
        std::uint64_t next_cancellation{};
        std::map<std::uint32_t, std::uint32_t> depot_stations;
        void apply_strategy_commands();
        void process_strategy_intent(const StrategyIntent& intent);
        enum class DispatchStage { Deadhead, Delivery, Assignment, Roster, Wake };
        void (*dispatch_fault)(DispatchStage){};
        void check_dispatch_fault(DispatchStage stage) const {
            if (dispatch_fault) dispatch_fault(stage);
        }
        void apply_cancellation_commands();
        void reconcile_delivery_commitments();
        std::optional<agents::ControlPermit> strategy_permit(std::uint32_t ship) const noexcept;
        bool delivery_loaded(const Mission& mission) const;
        void finish_delivery_mission(std::uint32_t ship, bool confirm_current_effect = false);
        bool depot_available(std::uint32_t ship, std::uint32_t beacon) const;
        bool at_depot(const Spacecraft& ship, std::uint32_t beacon) const;
        void assign_delivery_task(const DeliveryOrder& order, std::uint32_t start, Route witness);
        agents::AgentRuntime runtime;
        CivilianSchedule schedule;
        CivilianScheduleStats schedule_stats;
        std::map<std::uint32_t, Mission> missions;
        detail::WakeIndex wake_index;
        std::vector<std::uint32_t> work_ids;
        void awaken(std::uint32_t ship);
        void index_next(std::uint32_t ship, SimTick tick);
        bool has_live_subscription(const Mission& mission) const;
        std::map<std::uint32_t, PlayerCommand> player_commands;
        std::map<std::uint32_t, CivilianService> service_points;
        std::map<std::uint32_t, agents::StationService> services;
        std::optional<agents::ObservationFrame> frame;
        std::set<std::uint32_t> occupied_gates;
        std::uint64_t now{};
        bool stepped{};
        std::uint64_t next_service_ticket{};
        std::map<std::uint32_t, CivilianInspection> last_logged;
        std::deque<CivilianLogEntry> journal;

        void apply_events(std::uint64_t tick) override;
        bool decision_due(const agents::AgentRecord& agent, std::uint64_t tick) override;
        void build_observation_frame();
        std::optional<agents::OwnState> observe(agents::AgentRecord& agent, std::uint64_t tick) override;
        agents::PlanningInput evaluate(const agents::AgentRecord& agent,
                                       const agents::OwnState& observed) const override;
        agents::PlannerOutcome plan(const agents::AgentRecord& agent, const agents::OwnState& observed,
            std::uint32_t goal, std::size_t expansion_limit) const override;
        void continue_accepted(std::size_t& remaining) override;
        std::optional<agents::ActionOutcome> execute(const agents::AgentCommand& command) override;
        RouteGraph knowledge_graph(const agents::AgentRecord& agent, bool reserve) const;
        void learn_refusal(std::uint32_t ship, Mission& mission, WarpIssue issue);
        bool start_segment(std::uint32_t ship, Mission& mission, std::size_t& budget);
        bool in_beacon_zone(const Spacecraft& ship, std::uint32_t beacon) const;
        bool at_work_point(const Spacecraft& ship, const Mission& mission, std::uint32_t beacon) const;
        agents::ApproachStatus approach_to_beacon(std::uint32_t ship, Mission& mission, std::uint32_t beacon);
        static bool critical_for_service(const Spacecraft& ship) noexcept;
        bool request_service(const Spacecraft& ship, Mission& mission, std::uint32_t station,
            agents::ServiceKind kind);
        void apply_pending(std::uint32_t ship, Mission& mission);
        void report(std::uint32_t ship, Mission& mission, agents::ActionOutcome result);

    public:
        explicit AgentSimulation(Simulation& world, CivilianSchedule settings = {})
            : simulation(world), bound_session(world.session_generation()), schedule(settings) {}
        CivilianDetail detail(std::uint32_t ship) const;
        CivilianScheduleStats stats() const noexcept { return schedule_stats; }
        bool assign(std::uint32_t ship, CivilianTask task, std::uint32_t current_beacon);
        void configure_strategy(factions::FactionId faction);
        std::optional<factions::FactionId> strategy_faction() const noexcept { return strategy_permission; }
        bool add_depot(std::uint32_t beacon, std::uint64_t stock, std::uint64_t capacity,
                       std::uint64_t desired, std::uint32_t station = 0,
                       CargoKind kind = CargoKind::Materials);
        const std::map<std::uint32_t, Depot>& depots() const noexcept { return logistics.depots(); }
        bool can_view_dispatch(std::uint32_t ship) const;
        bool can_dispatch(std::uint32_t ship) const;
        bool can_cancel_delivery(std::uint64_t order) const;
        std::uint64_t cancel_delivery(std::uint64_t order);
        const CancellationReceipt* cancellation_receipt(std::uint64_t id) const noexcept;
        std::uint64_t submit_delivery(std::uint32_t ship, std::uint32_t source,
                                      std::uint32_t destination, std::uint64_t amount);
        const DeliveryOrder* delivery_order(std::uint64_t id) const noexcept { return logistics.get(id); }
        std::uint64_t cargo_lost() const noexcept { return logistics.lost(); }
        bool add_service(CivilianService service);
        bool set_service_enabled(std::uint32_t station, agents::ServiceKind kind, bool enabled);
        void tick(std::uint64_t step);
        bool complete(std::uint32_t ship) const;
        std::vector<std::uint32_t> visited(std::uint32_t ship) const;
        bool request_control(std::uint32_t ship, agents::Controller owner);
        WarpCommandResult manual_travel(std::uint32_t ship, agents::ControlPermit permit, const Route& route);
        bool manual_docking(std::uint32_t ship, agents::ControlPermit permit);
        bool cancel_service(std::uint32_t ship);
        std::optional<CivilianInspection> inspection(std::uint32_t ship) const;
        const std::deque<CivilianLogEntry>& trace() const noexcept { return journal; }
        std::optional<CivilianAgentView> inspect(std::uint32_t ship) const noexcept;
};

}
