#include "sim/world/frontier.hpp"

#include <algorithm>
#include <utility>

namespace sim {
namespace {

StationDecision decide(const StationController& controller, travel::Tick now, const Depot& stock,
                       std::uint64_t incoming, std::uint64_t outgoing, bool resources) {
    using agents::ActionKind;
    using agents::NeedLevel;
    StationDecision result{now};
    if (controller.mode == StationControl::Passive) return result;
    const auto shortage = stock.shortage() - std::min(stock.shortage(), incoming);
    const bool surplus = stock.surplus() > outgoing && stock.surplus() - outgoing > controller.export_reserve;
    const bool mine = controller.extraction && resources && stock.stock + stock.reserved_in < stock.capacity;
    if (controller.mode == StationControl::Automatic) return {now, shortage, mine, surplus || mine};

    // Дефицит важнее экспорта. Для добывающего узла план может включать
    // подготовку следующей партии, пока предыдущая ещё доступна для вывоза.
    constexpr std::uint32_t supplied = 1, produced = 2, offered = 4;
    const auto goal = agents::choose_goal({
        {supplied, NeedLevel::Service, 100, shortage > 0},
        {produced | offered, NeedLevel::Normal, 60, mine},
        {offered, NeedLevel::Normal, 40, surplus}
    }, NeedLevel::Normal, {}, 0);
    if (!goal.id) return result;
    agents::GoapProblem problem({}, {*goal.id, 0}, [&](agents::PlanningState state) {
        std::vector<agents::PlanningTransition> actions;
        const auto add = [&](ActionKind kind, std::uint64_t effect) {
            auto next = state;
            next.facts |= effect;
            actions.push_back({next, {kind, controller.depot, 0}, 1});
        };
        if (shortage && !(state.facts & supplied)) add(ActionKind::RequestSupply, supplied);
        if (mine && !(state.facts & produced)) add(ActionKind::CommissionMining, produced);
        if ((surplus || (state.facts & produced)) && !(state.facts & offered)) add(ActionKind::OfferCargo, offered);
        return actions;
    });
    search::SearchSolver<agents::PlannedAction, agents::GoapProblem::Cost> solver;
    const auto plan = solver.dijkstra(problem, {8});
    if (plan.is_found()) {
        for (const auto& action : plan.path) {
            if (action.kind == ActionKind::RequestSupply) result.requested = shortage;
            if (action.kind == ActionKind::CommissionMining) result.mine = true;
            if (action.kind == ActionKind::OfferCargo) result.offer = true;
        }
    }
    return result;
}

} // namespace

const StationController* Frontier::station_controller(std::uint32_t station) const {
    const auto& world = simulation.world_entities();
    return world.try_get<StationController>(world.resolve(station));
}

double Frontier::terminal_range(std::uint32_t station) const {
    const auto& world = simulation.world_entities();
    const auto* terminal = world.try_get<CargoTerminal>(world.resolve(station));
    return terminal ? terminal->range_m : 0.;
}

// Добываем за модельную секунду. Зарезервированная для бортов руда уже недоступна.
void Frontier::produce(const Outpost& port, StationController& controller) {
    auto& ledger = agents.logistics;
    const auto& stock = ledger.depots().at(port.depot);
    const auto* rig = mining_rig(simulation.world_entities(), port.station);
    const auto* host = simulation.find_station(port.station);
    if (!rig || !host || !host->operational() || !stock.field) return;
    auto& site = ledger.deposits[*stock.field];
    const auto* system = simulation.find_star_system(site.system);
    const auto* parent = find_celestial_body(*system, site.parent);
    const auto point = parent->body.position + site.offset_at(parent->mass, simulation.time());
    if ((point - host->structural_origin()).length() > rig->reach_m) return;
    const auto room = stock.capacity - stock.stock - stock.reserved_in;
    const auto limit = std::min(room, site.available());
    if (!limit) return;
    controller.extraction_progress += rig->lots_per_second / site.difficulty;
    const auto amount = controller.extraction_progress >= double(limit) ?
        limit : static_cast<std::uint64_t>(controller.extraction_progress);
    if (!amount || !ledger.supply(port.depot, amount, site.mineral)) return;
    controller.extraction_progress -= double(amount);
    if (amount == limit) controller.extraction_progress = 0;
    site.remaining -= amount;
    activity.mined += amount;
    reports[port.owner][*stock.field] = site;
}

bool Frontier::set_station_control(std::uint32_t station, StationControl mode) {
    auto& world = simulation.world_entities();
    auto* controller = world.try_get<StationController>(world.resolve(station));
    if (!controller || (!consumption_period && mode != StationControl::Passive)) return false;
    controller->mode = mode;
    controller->decision = {};
    return true;
}

void Frontier::plan_stations(const std::map<std::uint32_t, std::uint64_t>& incoming,
                             const std::map<std::uint32_t, std::uint64_t>& outgoing) {
    const auto pending = [](const auto& amounts, auto id) {
        const auto found = amounts.find(id);
        return found == amounts.end() ? 0 : found->second;
    };
    auto& world = simulation.world_entities();
    for (auto [entity, controller] : world.view<StationController>()) {
        const auto& stock = agents.depots().at(controller.depot);
        const auto* station = simulation.find_station(stock.station);
        const auto now = simulation.tick();
        StationDecision next{now};
        if (station && station->operational()) {
            const auto sites = local_deposits.find(station->current_system_id);
            const auto* field = agents.logistics.field(stock);
            const bool resources = controller.extraction && (field ? field->available() > 0 :
                sites != local_deposits.end() && std::ranges::any_of(sites->second, [&](auto id) {
                    return agents.logistics.deposits[id].available() > 0;
                }));
            next = decide(controller, now, stock, pending(incoming, controller.depot),
                          pending(outgoing, controller.depot), resources);
        }
        auto& previous = controller.decision;
        if (previous.requested == next.requested && previous.mine == next.mine && previous.offer == next.offer) continue;
        previous = next;
        auto& history = controller.history;
        if (history.size() >= 8) history.erase(history.begin());
        history.push_back(next);
    }
}

} // namespace sim
