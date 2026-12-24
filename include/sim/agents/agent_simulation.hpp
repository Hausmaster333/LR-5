#pragma once

#include "sim/agents/wake_index.hpp"
#include "sim/agents/world_agent_store.hpp"

#include <agents/runtime.hpp>
#include <agents/approach.hpp>
#include <agents/station_service.hpp>
#include <sim/simulation.hpp>
#include <sim/navigation/hierarchical_navigation.hpp>
#include <sim/agents/logistics.hpp>

#include <deque>
#include <map>
#include <unordered_map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

namespace sim {

struct StationServiceTask {
    std::uint32_t client;
    agents::ServiceKind kind;
};

struct CivilianTask {
    std::uint32_t id;
    agents::Role role;
    std::uint32_t pickup;
    std::vector<std::uint32_t> objectives;
    std::optional<worldgen::HybridProfile> free_warp{};
    bool use_a_star{};
    std::optional<StationServiceTask> service{};
    bool local_charts{};
    bool reposition{};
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
    // 0 сохраняет исходную частоту решений. Интервал ограничен периодом статуса.
    travel::Tick scout_interval{};
    // Завершивший разведку агент без срочных нужд просыпается по событиям и для опроса статуса.
    bool idle_scout_sleep{};
};

struct CivilianScheduleStats {
    std::uint64_t detailed{};
    std::uint64_t aggregate{};
    std::uint64_t deferred{};
    std::uint64_t selected{};
};

// Отдельный управляющий слой над существующей симуляцией; не владеет физикой.
class AgentSimulation final : private agents::AgentDomain {
    friend class Simulation;
    friend class Frontier;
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

        struct WorkAssignment {
            using StableStorage = void;
            using SnapshotStorage = void;

            CivilianTask task;
            std::optional<std::uint64_t> delivery;
            std::optional<Route> strategy_route;
            std::optional<bool> logistics_access;
            std::uint32_t route_anchor{};
        };

        struct WorkKnowledge {
            using StableStorage = void;
            using SnapshotStorage = void;

            std::optional<WorkReadiness> readiness;
            std::optional<std::uint64_t> published_topology;
            std::size_t contact_count{};
            agents::ObservationStatus observation = agents::ObservationStatus::Valid;
            std::vector<std::uint32_t> blocked_objectives;
            std::map<std::uint32_t, ServiceNotice> known_services;
            std::map<std::uint32_t, std::pair<bool, double>> known_edge_policy;
            std::map<std::uint32_t, std::uint64_t> denied_access;
        };

        struct WorkProgress {
            using StableStorage = void;
            using SnapshotStorage = void;

            bool work_retired{};
            std::vector<std::uint32_t> visited;
            std::uint64_t revision{1};
            WarpIssue refusal{WarpIssue::None};
            std::optional<std::uint64_t> observed_controller_epoch;
            std::optional<CivilianDetail> last_detail;
        };

        struct WorkExecution {
            using StableStorage = void;
            using SnapshotStorage = void;

            std::optional<std::uint64_t> retired_travel;
            std::optional<agents::IssuedAction> pending;
            std::optional<agents::ControlPermit> service_permit;
            std::uint64_t service_ticket{};
            std::uint32_t reserved_station{};
            std::size_t next_leg{};
            std::uint32_t leg_destination{};
            std::optional<std::uint64_t> approach_started;
            double best_approach{};
            double best_approach_speed{};
            std::uint64_t last_progress{};
            bool deferred_navigation{};
            bool route_cost_changed{};
            std::optional<std::pair<std::size_t, std::uint64_t>> route_repair_attempt;
        };

        struct Mission {
            WorkAssignment& assignment;
            WorkKnowledge& knowledge;
            WorkProgress& progress;
            WorkExecution& execution;
        };

        class Missions {
            private:
                Simulation& simulation;
                std::map<std::uint32_t, ecs::Entity> actors;

            public:
                explicit Missions(Simulation& world) : simulation(world) {}
                bool contains(std::uint32_t actor) const { return actors.contains(actor); }
                std::optional<Mission> find(std::uint32_t actor) const;
                Mission at(std::uint32_t actor) const;
                void emplace(std::uint32_t actor, WorkAssignment data);
                void replace(std::uint32_t actor, WorkAssignment data);
                void erase(std::uint32_t actor);
                const auto& index() const { return actors; }
        };

        struct PlayerCommand {
            agents::ControlPermit permit;
            std::optional<Route> travel;
        };

        Simulation& simulation;
        const std::uint64_t bound_session;
        bool current_session() const noexcept { return simulation.session_generation() == bound_session; }
        void require_current_session() const;
        bool references_model(std::uint32_t id) const;
        LogisticsLedger logistics;
        HierarchicalNavigation strategic_navigation;
        std::optional<factions::FactionId> strategy_permission;
        std::uint64_t strategy_epoch{};
        bool session_owned{};
        void advance(std::uint64_t step);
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
        bool delivery_loaded(std::uint32_t ship, const Mission& mission) const;
        void finish_delivery_mission(std::uint32_t ship, bool confirm_current_effect = false);
        bool depot_available(std::uint32_t ship, std::uint32_t beacon) const;
        bool at_depot(const FlightRead& ship, std::uint32_t beacon) const;
        void assign_delivery_task(const DeliveryOrder& order, std::uint32_t start, Route witness);
        agents::AgentRuntime<WorldAgentStore> runtime;
        CivilianSchedule schedule;
        CivilianScheduleStats schedule_stats;
        Missions missions;
        detail::WakeIndex wake_index;
        std::vector<std::uint32_t> work_ids;
        std::vector<std::uint32_t> completed_surveys;
        travel::Tick status_phase(const agents::AgentRead& agent) const;
        void awaken(std::uint32_t ship);
        void index_next(std::uint32_t ship, SimTick tick);
        bool has_live_subscription(const Mission& mission) const;
        std::map<std::uint32_t, PlayerCommand> player_commands;
        std::map<std::uint32_t, std::uint32_t> service_beacons; // Станция → маяк для подхода
        struct StationServices {
            using SnapshotStorage = void;

            std::unique_ptr<agents::StationService> service;

            StationServices(std::uint64_t fuel, std::uint64_t repairs)
                : service(std::make_unique<agents::StationService>(fuel, repairs)) {}
            StationServices(const StationServices& other)
                : service(std::make_unique<agents::StationService>(*other.service)) {}
            StationServices(StationServices&&) noexcept = default;
            StationServices& operator=(StationServices&&) noexcept = default;
        };
        static void clear_snapshot(Simulation& world);
        agents::StationService* find_service(std::uint32_t station) const noexcept;
        agents::StationService& station_service(std::uint32_t station) const;
        std::optional<agents::ObservationFrame> frame;
        std::uint64_t now{};
        bool stepped{};
        std::uint64_t next_service_ticket{};
        std::unordered_map<std::uint32_t, CivilianInspection> last_logged;
        std::deque<CivilianLogEntry> journal;

        void apply_events(std::uint64_t tick) override;
        bool decision_due(const agents::AgentRead& agent, std::uint64_t tick) override;
        void build_observation_frame();
        std::optional<agents::OwnState> observe(agents::AgentRecord& agent, std::uint64_t tick) override;
        agents::PlanningInput evaluate(const agents::AgentRead& agent,
                                       const agents::OwnState& observed) const override;
        agents::PlannerOutcome plan(const agents::AgentRead& agent, const agents::OwnState& observed,
            std::uint32_t goal, std::size_t expansion_limit) const override;
        void continue_accepted(std::size_t& remaining) override;
        std::optional<agents::ActionOutcome> execute(const agents::AgentCommand& command) override;
        NavigationView knowledge_graph(const agents::AgentRead& agent, bool reserve) const;
        void learn_refusal(std::uint32_t ship, Mission& mission, WarpIssue issue);
        bool start_segment(std::uint32_t ship, Mission& mission, std::size_t& budget);
        bool in_beacon_zone(const FlightRead& ship, std::uint32_t beacon) const;
        bool at_work_point(const FlightRead& ship, const Mission& mission, std::uint32_t beacon) const;
        agents::ApproachStatus approach_to_beacon(std::uint32_t ship, Mission& mission, std::uint32_t beacon);
        static bool critical_for_service(const FlightRead& ship) noexcept;
        bool request_service(const FlightRead& ship, Mission& mission, std::uint32_t station,
            agents::ServiceKind kind);
        bool supports_action(std::uint32_t actor, agents::ActionKind action) const;
        bool service_client_ready(std::uint32_t station, const StationServiceTask& task) const;
        void apply_service_action(std::uint32_t actor, std::uint32_t client, std::uint32_t station,
            Mission& mission, agents::ActionKind action);
        void clear_cargo(std::uint32_t ship);
        void apply_pending(std::uint32_t ship, Mission& mission);
        void report(std::uint32_t ship, Mission& mission, agents::ActionOutcome result);

    public:
        explicit AgentSimulation(Simulation& world, CivilianSchedule settings = {});
        ~AgentSimulation() override;
        AgentSimulation(const AgentSimulation&) = delete;
        AgentSimulation& operator=(const AgentSimulation&) = delete;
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
                                      std::uint32_t destination, std::uint64_t amount,
                                      DeliveryPurpose purpose = DeliveryPurpose::Transfer);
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
        std::vector<agents::ActionKind> remaining_plan(std::uint32_t ship) const;
        const std::deque<CivilianLogEntry>& trace() const noexcept { return journal; }
        std::optional<CivilianAgentView> inspect(std::uint32_t ship) const noexcept;
};

}
