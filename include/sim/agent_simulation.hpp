#pragma once

#include <agents/runtime.hpp>
#include <agents/station_service.hpp>
#include <sim/Simulation.hpp>

#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace sim {

struct CivilianTask {
    std::uint32_t id;
    agents::Role role;
    std::uint32_t pickup;
    std::vector<std::uint32_t> objectives;
};

struct CivilianService {
    std::uint32_t station;
    std::uint32_t beacon;
    std::uint64_t fuel;
    std::uint64_t repairs;
};

// Отдельный управляющий слой над существующей симуляцией; не владеет физикой.
class AgentSimulation final : private agents::AgentDomain {
    private:
        struct Mission {
            CivilianTask task;
            std::uint32_t current_beacon;
            bool loaded{};
            std::vector<std::uint32_t> visited;
            std::vector<agents::Contact> contacts;
            std::map<std::uint32_t, std::pair<bool, bool>> known_services;
            std::uint64_t revision{1};
            std::optional<agents::IssuedAction> pending;
            std::uint64_t service_ticket{};
            std::uint32_t reserved_station{};
            std::size_t next_leg{};
            std::uint32_t leg_destination{};
        };

        Simulation& simulation;
        agents::AgentRuntime runtime;
        std::map<std::uint32_t, Mission> missions;
        std::map<std::uint32_t, CivilianService> service_points;
        std::map<std::uint32_t, agents::StationService> services;
        std::optional<agents::ObservationFrame> frame;
        std::uint64_t now{};
        std::uint64_t next_service_ticket{};

        void apply_events(std::uint64_t tick) override;
        std::optional<agents::OwnState> observe(agents::AgentRecord& agent, std::uint64_t tick) override;
        agents::PlanningInput evaluate(const agents::AgentRecord& agent,
                                       const agents::OwnState& observed) const override;
        agents::PlannerOutcome plan(const agents::AgentRecord& agent, const agents::OwnState& observed,
            std::uint32_t goal, std::size_t expansion_limit) const override;
        void continue_accepted() override;
        std::optional<agents::ActionOutcome> execute(const agents::AgentCommand& command) override;
        RouteGraph knowledge_graph(const agents::AgentRecord& agent, bool reserve) const;
        bool start_segment(std::uint32_t ship, Mission& mission);
        bool request_service(const Spacecraft& ship, Mission& mission, std::uint32_t station,
            agents::ServiceKind kind);
        void apply_pending(std::uint32_t ship, Mission& mission);
        void report(std::uint32_t ship, Mission& mission, agents::ActionOutcome result);

    public:
        explicit AgentSimulation(Simulation& world) : simulation(world) {}
        bool assign(std::uint32_t ship, CivilianTask task, std::uint32_t current_beacon);
        bool add_service(CivilianService service);
        bool set_service_enabled(std::uint32_t station, agents::ServiceKind kind, bool enabled);
        void tick(std::uint64_t step);
        bool complete(std::uint32_t ship) const;
        std::vector<std::uint32_t> visited(std::uint32_t ship) const;
        bool request_control(std::uint32_t ship, agents::Controller owner);
        WarpCommandResult manual_travel(std::uint32_t ship, agents::ControlPermit permit, const Route& route);
        bool cancel_service(std::uint32_t ship);
        agents::AgentRecord* inspect(std::uint32_t ship) noexcept { return runtime.agents().find(ship); }
};

}
