#include "app/application.hpp"
#include "app/view_model.hpp"
#include "sim/agents/agent_simulation.hpp"

#include <algorithm>
#include <cmath>

namespace {

using Filter = app::AgentRoster::Filter;

std::string current_action(const sim::AgentActivity& agent, const app::WarpPresentation& flight) {
    if (agent.collision) return agent.collision->maneuvering ? "Уклонение" : "Нет тяги для уклонения";
    if (flight.waiting_exit()) return "Ожидание выхода";
    if (flight.remote()) return "Транзит  " + std::to_string(std::lround(100 * flight.progress)) + "%";
    if (flight.phase == sim::WarpState::Preparing) return "Подготовка к варпу";
    if (flight.phase == sim::WarpState::Opening) return "Вход в варп";
    if (flight.phase == sim::WarpState::Exiting) return "Выход из варпа";
    if (agent.weather_wait || agent.weather_detour || agent.mandatory || (agent.idle && !agent.maintenance))
        return app::decision_label(agent);
    if (agent.cursor < agent.steps.size()) return app::active_action_label(agent.steps[agent.cursor].kind, agent.cargo_phase);
    return agent.goal ? "Ожидание плана" : "Ожидание задания";
}

} // namespace

void app::AgentRoster::reset_results() {
    rows.clear();
    first = cursor = 0;
    refresh_at = 0;
}

void app::AgentRoster::move(int delta) {
    if (rows.empty()) return;
    cursor = static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(
        static_cast<std::ptrdiff_t>(cursor) + delta, 0, static_cast<std::ptrdiff_t>(rows.size() - 1)));
    if (cursor < first) first = cursor;
    if (cursor >= first + capacity) first = cursor + 1 - capacity;
    first = std::min(first, rows.size() > capacity ? rows.size() - capacity : 0);
}

void Application::refresh_roster() {
    // Между кадрами храним только значения для интерфейса. Шаг ИИ может заменить план.
    auto& rows = roster.rows;
    const auto selected = rows.empty() ? std::optional<std::uint32_t>{} : std::optional{rows[roster.cursor].id};
    rows.clear();
    roster.total = 0;
    const auto needle = app::fold(roster.query);
    const auto matches = [&](const std::string& field) {
        return app::fold(utf8(field)).find(needle) != sf::String::InvalidPos;
    };
    const bool dispatch = observer_mode == ObserverMode::Strategy;
    if (roster.filter == Filter::Stations) {
        for (const auto& station : simulation_state.stations()) {
            ++roster.total;
            const auto* controller = game.station_controller(station.id);
            const auto* system = simulation_state.map_system(station.current_system_id);
            const auto* role = !controller || controller->mode == sim::StationControl::Passive ? "Склад" :
                controller->extraction ? "Добывающая" : "Снабжение";
            auto name = station.name + " №" + std::to_string(station.id);
            auto location = system ? system->name : std::string("—");
            std::string action = "Пассивная";
            if (!station.operational()) action = "Не работает";
            else if (controller && controller->mode != sim::StationControl::Passive) {
                const auto& depot = game.civilians().depots().at(controller->depot);
                action = app::station_action(controller->decision, depot.reserved_in > 0);
            }
            if (needle.getSize() && !matches(name) && !matches(role) && !matches(location) && !matches(action)) continue;
            rows.push_back({station.id, std::move(name), role, std::move(location), std::move(action), false, false});
        }
    } else {
        for (const auto& ship : simulation_state.spacecrafts()) {
            if (!ship.alive()) continue;
            const auto agent = game.civilians().activity(ship.id);
            if (dispatch) {
                if (!game.civilians().can_view_dispatch(ship.id)) continue;
            } else if (!agent || agent->owner != agents::Controller::Agent) continue;
            ++roster.total;
            const auto flight = app::warp_presentation(ship.warp_drive, simulation_state.tick());
            bool working = dispatch ? !game.civilians().can_dispatch(ship.id) || (agent && agent->mandatory)
                : !agent->idle || agent->maintenance || agent->collision || flight.remote();
            const bool alert = agent && agent->collision.has_value();
            const auto* order = dispatch ? game.civilians().active_delivery(ship.id) : nullptr;
            if (dispatch && !order) {
                const auto pending = strategy.orders.find(ship.id);
                if (pending != strategy.orders.end()) {
                    const auto* saved = game.civilians().delivery_order(pending->second);
                    if (saved && saved->status == sim::DeliveryStatus::Queued) order = saved;
                }
            }
            if (order) working = true;
            if (roster.filter == Filter::Deliveries && !order) continue;
            if ((roster.filter == Filter::Working && !working) ||
                (roster.filter == Filter::Idle && working) ||
                (roster.filter == Filter::Transit && !flight.remote()) ||
                (roster.filter == Filter::Avoiding && !alert)) continue;

            auto name = (ship.name.empty() ? std::string("Борт") : ship.name) + " №" + std::to_string(ship.id);
            const auto* role = agent && agent->idle && !flight.remote() ? "На дежурстве" : agent ? app::role_name(agent->role) : "Перевозчик";
            std::string location;
            if (flight.remote()) {
                const auto [from, to] = app::transit_points(simulation_state, ship.warp_drive.execution);
                location = from + " → " + to;
            } else {
                const auto* system = simulation_state.map_system(ship.current_system_id);
                location = system ? system->name : "Неизвестно";
            }
            auto action = agent ? current_action(*agent, flight) : std::string("Нет задания");
            if (dispatch && !working) action = "Доступен для рейса";
            if (order && roster.filter == Filter::Deliveries) {
                const auto place = [&](auto id) {
                    const auto& depots = game.civilians().depots();
                    const auto* system = depots.contains(id) ? simulation_state.map_system_for_beacon(depots.at(id).beacon) : nullptr;
                    return system ? system->name + " / " + std::to_string(id) : std::string("—");
                };
                name = "№" + std::to_string(order->id) + "   /   Борт " + std::to_string(ship.id);
                location = place(order->source) + " → " + place(order->destination);
                const auto status = agent && agent->cargo_phase == sim::CargoPhase::Mining ? "Добыча" :
                    order->status == sim::DeliveryStatus::InCargo ? "На борту" :
                    order->status == sim::DeliveryStatus::Queued ? "В очереди" : "Резерв";
                action = std::to_string(order->amount) + "  ·  " + status;
            }
            if (needle.getSize() != 0 && !matches(name) && !matches(role) && !matches(location) && !matches(action)) continue;
            rows.push_back({ship.id, std::move(name), role, std::move(location), std::move(action),
                            flight.remote(), alert});
        }
    }
    std::ranges::sort(rows, {}, &app::AgentRoster::Row::id);
    if (selected) {
        const auto it = std::ranges::lower_bound(rows, *selected, {}, &app::AgentRoster::Row::id);
        if (it != rows.end() && it->id == *selected) roster.cursor = it - rows.begin();
    }
    if (rows.empty()) roster.first = roster.cursor = 0;
    else roster.move(0);
    roster.refresh_at = visual_time + 0.25;
}

void Application::select_roster_row(std::size_t index) {
    if (index >= roster.rows.size()) return;
    const auto id = roster.rows[index].id;
    if (roster.filter == Filter::Stations) {
        if (!simulation_state.find_station(id)) refresh_roster();
        else if (observer_mode == ObserverMode::Strategy) set_observer_mode(ObserverMode::Sandbox, id);
        else follow_object(id);
        return;
    }
    const auto* ship = simulation_state.find_spacecraft(id);
    if (observer_mode == ObserverMode::Strategy) {
        if (!ship || !game.civilians().can_view_dispatch(id)) {
            refresh_roster();
            return;
        }
        strategy.ship = id;
        strategy.amount = 1;
        strategy.confirming = false;
        strategy.notice.clear();
        const auto* current = game.civilians().active_delivery(id);
        if (current) strategy.orders[id] = current->id;
        if (const auto* order = selected_strategy_receipt();
            order && (order->status == sim::DeliveryStatus::Queued ||
                      order->status == sim::DeliveryStatus::Reserved || order->status == sim::DeliveryStatus::InCargo)) {
            strategy.source = order->source;
            strategy.destination = order->destination;
            strategy.amount = order->amount;
        } else if (!game.civilians().can_dispatch(id)) {
            strategy.notice = "Сейчас занят · выберите свободный борт";
        }
        roster = {};
        return;
    }
    const auto agent = game.civilians().inspect(id);
    if (!ship || !ship->alive() || !agent || agent->permit.owner != agents::Controller::Agent) {
        refresh_roster();
        return;
    }
    follow_object(id);
}

void Application::handle_roster_key(sf::Keyboard::Key key) {
    using Key = sf::Keyboard;
    switch (key) {
        case Key::Escape:
        case Key::Tab: roster = {}; break;
        case Key::Up: roster.move(-1); break;
        case Key::Down: roster.move(1); break;
        case Key::PageUp: roster.move(-static_cast<int>(roster.capacity)); break;
        case Key::PageDown: roster.move(static_cast<int>(roster.capacity)); break;
        case Key::Enter:
            if (roster.refresh_at == 0) refresh_roster();
            select_roster_row(roster.cursor);
            break;
        default: break;
    }
}

void Application::handle_roster_text(sf::Uint32 code) {
    auto& query = roster.query;
    if (code == 8 && query.getSize() != 0) query.erase(query.getSize() - 1);
    else if (code >= 32 && code != 127 && query.getSize() < 48) query += code;
    else return;
    roster.reset_results();
}

void Application::handle_roster_click(sf::Vector2f point) {
    if (roster.close.contains(point)) {
        roster = {};
    } else if (roster.clear.contains(point)) {
        roster.query.clear();
        roster.reset_results();
    } else if (roster.list.contains(point)) {
        const auto index = static_cast<std::size_t>((point.y - roster.list.top) * roster.capacity / roster.list.height);
        select_roster_row(roster.first + index);
    } else if (roster.scroll.contains(point) && roster.rows.size() > roster.capacity) {
        const auto ratio = (point.y - roster.scroll.top) / roster.scroll.height;
        roster.cursor = static_cast<std::size_t>(ratio * (roster.rows.size() - 1));
        roster.first = roster.cursor > roster.capacity / 2 ? roster.cursor - roster.capacity / 2 : 0;
        roster.move(0);
    } else {
        for (std::size_t i = 0; i < roster.filters.size(); ++i) {
            if (roster.filters[i].contains(point)) {
                roster.filter = static_cast<Filter>(i);
                roster.reset_results();
                break;
            }
        }
    }
}
