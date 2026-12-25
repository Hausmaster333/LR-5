#include "sim/agents/agent_simulation.hpp"
#include "app/application.hpp"

#include <algorithm>
#include <array>
#include <iterator>
#include <cmath>
#include <string>
#include <vector>

namespace {

const sf::Color ink(238, 233, 218);
const sf::Color subdued(173, 175, 168);
const sf::Color amber(230, 172, 102);
const sf::Color rule_color(87, 89, 81);

} // namespace

sf::FloatRect Application::strategy_panel_bounds() const {
    const auto size = window.getSize();
    const float scale = std::min(ui_scale(), std::max(0.55f, size.x / 1040.0f));
    const float margin = 28.0f * scale;
    const float height = std::min(142.0f * scale, static_cast<float>(size.y));
    return {margin, std::max(0.0f, size.y - height - margin),
        std::max(0.0f, size.x - 2.0f * margin), height};
}

void Application::refresh_strategy_draft() {
    if (!game.civilians().strategy_faction()) return;
    if (!strategy.ship || !game.civilians().can_view_dispatch(*strategy.ship)) {
        strategy.ship.reset();
        for (const auto& ship : simulation_state.spacecrafts()) {
            if (game.civilians().can_dispatch(ship.id) && (!strategy.ship || ship.id < *strategy.ship))
                strategy.ship = ship.id;
        }
    }
    const auto& depots = game.civilians().depots();
    if (!strategy.source || !depots.contains(*strategy.source)) {
        strategy.source.reset();
        const auto stocked = std::find_if(depots.begin(), depots.end(), [](const auto& entry) {
            return entry.second.surplus() > 0;
        });
        if (stocked != depots.end()) strategy.source = stocked->first;
        else if (!depots.empty()) {
            const auto available = std::find_if(depots.begin(), depots.end(), [](const auto& entry) {
                return entry.second.stock > entry.second.reserved_out;
            });
            strategy.source = (available != depots.end() ? available : depots.begin())->first;
        }
    }
    if (!strategy.destination || !depots.contains(*strategy.destination) ||
        strategy.destination == strategy.source) {
        strategy.destination.reset();
        for (const auto& [id, depot] : depots) {
            if (id == strategy.source || depot.stock + depot.reserved_in >= depot.capacity) continue;
            if (!strategy.destination || depot.shortage() > depots.at(*strategy.destination).shortage())
                strategy.destination = id;
        }
    }
}

void Application::cycle_strategy_field(unsigned field, int direction) {
    if (!game.civilians().strategy_faction()) return;
    std::vector<std::uint32_t> options;
    if (field == 0) {
        dragging_camera = false;
        camera.zoom_remaining = 0;
        strategy.confirming = false;
        roster = {};
        roster.open = true;
        roster.filter = app::AgentRoster::Filter::Idle;
        refresh_roster();
        return;
    }
    for (const auto& [id, stock] : game.civilians().depots())
        if (field == 1 || id != strategy.source) options.push_back(id);
    if (options.empty()) return;
    auto& selected = field == 1 ? strategy.source : strategy.destination;
    const auto previous = selected ? std::find(options.begin(), options.end(), *selected) : options.end();
    if (previous == options.end()) selected = options.front();
    else if (direction < 0) selected = previous == options.begin() ? options.back() : *std::prev(previous);
    else selected = std::next(previous) == options.end() ? options.front() : *std::next(previous);
    strategy.confirming = false;
    strategy.notice.clear();
    refresh_strategy_draft();
}

const sim::DeliveryOrder* Application::selected_strategy_receipt() const {
    if (!strategy.ship || !game.civilians().can_view_dispatch(*strategy.ship))
        return nullptr;
    const auto found = strategy.orders.find(*strategy.ship);
    return found == strategy.orders.end() ? nullptr : game.civilians().delivery_order(found->second);
}

void Application::confirm_strategy_order() {
    if (!game.civilians().strategy_faction()) return;
    if (const auto* saved = selected_strategy_receipt();
        saved && (saved->status == sim::DeliveryStatus::Queued ||
                  saved->status == sim::DeliveryStatus::Reserved ||
                  saved->status == sim::DeliveryStatus::InCargo)) {
        strategy.notice = "У выбранного борта уже есть приказ";
        return;
    }
    if (!strategy.ship || !strategy.source || !strategy.destination) {
        strategy.confirming = false;
        strategy.notice = "Выберите борт и два склада";
        return;
    }
    const auto& depots = game.civilians().depots();
    if (!strategy.confirming && depots.contains(*strategy.source) && depots.contains(*strategy.destination)) {
        const auto& source = depots.at(*strategy.source);
        const auto& destination = depots.at(*strategy.destination);
        if (strategy.amount > source.stock - source.reserved_out ||
            strategy.amount > destination.capacity - destination.stock - destination.reserved_in) {
            strategy.notice = strategy.amount > source.stock - source.reserved_out ?
                "Недостаточно свободного груза" : "Недостаточно места на складе";
            return;
        }
    }
    if (!strategy.confirming && !game.civilians().can_dispatch(*strategy.ship)) {
        strategy.notice = "Борт недоступен для нового приказа";
        return;
    }
    if (!strategy.confirming) {
        strategy.confirming = true;
        strategy.notice.clear();
        return;
    }
    // Не пересобираем подтверждённый черновик: при изменении мира домен вернёт отказ.
    const auto ship = *strategy.ship;
    strategy.orders[ship] = game.civilians().submit_delivery(ship, *strategy.source,
                                                             *strategy.destination, strategy.amount);
    strategy.cancellations.erase(ship);
    strategy.confirming = false;
    strategy.notice.clear();
}

void Application::cancel_strategy_order() {
    if (strategy.confirming) {
        strategy.confirming = false;
        return;
    }
    const auto* receipt = selected_strategy_receipt();
    if (!receipt || !strategy.ship) return;
    if (game.civilians().can_cancel_delivery(receipt->id)) {
        if (const auto pending = strategy.cancellations.find(*strategy.ship); pending != strategy.cancellations.end()) {
            const auto* result = game.civilians().cancellation_receipt(pending->second);
            if (result && result->status == sim::CancellationStatus::Queued) return;
        }
        strategy.cancellations[*strategy.ship] = game.civilians().cancel_delivery(receipt->id);
        strategy.notice.clear();
    } else if (receipt->status == sim::DeliveryStatus::InCargo) {
        strategy.notice = "Груз уже на борту: отмена недоступна";
    }
}

void Application::adjust_order_amount(bool increase) {
    if (!strategy.ship) return;
    const auto* ship = simulation_state.find_spacecraft(*strategy.ship);
    if (!ship) return;
    if (increase && strategy.amount < ship->cargo_capacity_lots) ++strategy.amount;
    if (!increase && strategy.amount > 1) --strategy.amount;
    strategy.confirming = false;
    strategy.notice.clear();
}

std::vector<std::uint32_t> Application::system_depots() const {
    std::vector<std::uint32_t> result;
    if (!strategy.inspected_system) return result;
    for (const auto& [id, depot] : game.civilians().depots()) {
        const auto* system = simulation_state.map_system_for_beacon(depot.beacon);
        if (system && system->id == strategy.inspected_system) result.push_back(id);
    }
    return result;
}

std::optional<std::uint32_t> Application::inspected_depot() const {
    const auto stores = system_depots();
    for (auto id : {strategy.inspected_store, strategy.source, strategy.destination})
        if (id && std::ranges::find(stores, *id) != stores.end()) return id;
    if (stores.empty()) return {};
    return stores.front();
}

void Application::inspect_system_action(unsigned action) {
    if (!strategy.inspected_system) return;
    const auto* system = simulation_state.map_system(*strategy.inspected_system);
    if (!system) return;
    strategy.confirming = false;
    strategy.notice.clear();
    if (action == 2) {
        open_system_map(system->id);
        return;
    }
    const auto depot = inspected_depot();
    if (!depot) {
        strategy.notice = "В системе нет доступного склада";
        return;
    }
    if (action == 4 || action == 5) {
        const auto stores = system_depots();
        const auto i = std::ranges::find(stores, *depot) - stores.begin();
        strategy.inspected_store = stores[(i + (action == 4 ? stores.size() - 1 : 1)) % stores.size()];
        return;
    }
    if (action == 3) {
        const auto station = game.civilians().depots().at(*depot).station;
        if (simulation_state.find_station(station)) set_observer_mode(ObserverMode::Sandbox, station);
        return;
    }
    if (action == 1 && strategy.source == depot) {
        strategy.notice = "Выберите другой склад назначения";
        return;
    }
    if (action == 0) strategy.source = depot;
    else strategy.destination = depot;
    refresh_strategy_draft();
}

bool Application::handle_strategy_key(sf::Keyboard::Key key) {
    switch (key) {
        case sf::Keyboard::R:
            cycle_strategy_field(0, 1);
            if (roster.open) {
                roster.filter = app::AgentRoster::Filter::Deliveries;
                roster.reset_results();
                refresh_roster();
            }
            break;
        case sf::Keyboard::LBracket: adjust_order_amount(false); break;
        case sf::Keyboard::RBracket: adjust_order_amount(true); break;
        case sf::Keyboard::V:
            if (strategic_map_level == StrategicMapLevel::StarSystem) open_strategy_map(strategic_galaxy_id);
            else inspect_system_action(2);
            break;
        case sf::Keyboard::Tab: cycle_strategy_field(0, 1); break;
        case sf::Keyboard::Up: cycle_strategy_field(1, 1); break;
        case sf::Keyboard::Down: cycle_strategy_field(1, -1); break;
        case sf::Keyboard::Right: cycle_strategy_field(2, 1); break;
        case sf::Keyboard::Left: cycle_strategy_field(2, -1); break;
        case sf::Keyboard::Enter: confirm_strategy_order(); break;
        case sf::Keyboard::Delete: cancel_strategy_order(); break;
        default: break;
    }
    return true;
}

bool Application::handle_strategy_click(sf::Vector2f point) {
    if (strategy.ship && strategy.follow_ship.contains(point)) {
        set_observer_mode(ObserverMode::Sandbox, strategy.ship);
        return true;
    }
    if (strategic_map_level == StrategicMapLevel::Galaxy && strategy.inspector.contains(point)) {
        for (unsigned i = 0; i < strategy.system_actions.size(); ++i)
            if (strategy.system_actions[i].contains(point)) inspect_system_action(i);
        return true;
    }
    for (unsigned i = 0; i < strategy.amount_buttons.size(); ++i) {
        if (strategy.amount_buttons[i].contains(point)) {
            adjust_order_amount(i == 1);
            return true;
        }
    }
    const auto panel = strategy_panel_bounds();
    if (!panel.contains(point)) return false;
    if (panel.width < 1.f || panel.height < 1.f) return true;
    const auto row = (point.y - panel.top) / panel.height;
    const auto column = (point.x - panel.left) / panel.width;
    if (row >= 0.26f && row < 0.70f) {
        if (column < 0.23f) cycle_strategy_field(0, 1);
        else if (column < 0.49f) cycle_strategy_field(1, 1);
        else if (column < 0.76f) cycle_strategy_field(2, 1);
        else if (const auto* receipt = selected_strategy_receipt(); receipt &&
                 game.civilians().can_cancel_delivery(receipt->id)) cancel_strategy_order();
        else confirm_strategy_order();
    }
    return true;
}

void Application::draw_strategy_orders() {
    const auto p = strategy_panel_bounds();
    if (p.width < 1.f || p.height < 1.f) return;
    const float scale = p.height / 142.0f;
    const auto draw_rect = [&](float x, float y, float w, float h, sf::Color fill) {
        sf::RectangleShape shape({w, h});
        shape.setPosition(x, y);
        shape.setFillColor(fill);
        window.draw(shape);
    };
    const auto label = [&](const std::string& value, float x, float y, float width, float pixels,
                           sf::Color color) {
        sf::Text text;
        text.setFont(font);
        text.setCharacterSize(std::max(1u, static_cast<unsigned>(pixels * scale)));
        text.setPosition(x, p.top + y * scale);
        text.setFillColor(color);
        auto shown = utf8(value);
        text.setString(shown);
        while (shown.getSize() && text.getLocalBounds().width > width) {
            shown.erase(shown.getSize() - 1);
            text.setString(shown + sf::String(L"…"));
        }
        if (text.getLocalBounds().width <= width) window.draw(text);
    };
    strategy.system_actions = {};
    strategy.follow_ship = {};
    strategy.inspector = {};
    strategy.amount_buttons = {};
    draw_rect(p.left, p.top, p.width, p.height, sf::Color(13, 20, 31, 249));
    draw_rect(p.left, p.top, p.width, 1.0f, rule_color);
    const float margin = 14.0f * scale;
    const float left = p.left + margin;
    const auto wide = p.width - 2 * margin;
    if (!game.civilians().strategy_faction()) {
        label("Логистика недоступна · только обзор", left, 14, wide, 20, ink);
        label("Для приказов нужны полномочия во фракции", left, 44, wide, 16, subdued);
        return;
    }
    const auto faction = *game.civilians().strategy_faction();
    label("Перевозка   /   Фракция " + std::to_string(faction), left, 8, wide * .49f, 18, ink);
    if (strategy.ship) {
        strategy.follow_ship = {p.left + p.width * .49f + margin, p.top + 5 * scale, p.width * .27f - 2 * margin, 28 * scale};
        const auto& button = strategy.follow_ship;
        const bool hover = button.contains(sf::Vector2f(sf::Mouse::getPosition(window)));
        draw_rect(button.left, button.top, button.width, button.height,
            hover ? sf::Color(52, 72, 90) : sf::Color(32, 47, 64));
        label("F6   Следить за бортом", button.left + 10 * scale, 9, button.width - 16 * scale, 15, ink);
    }
    const auto quantity_x = p.left + p.width * .76f + margin;
    for (unsigned i = 0; i < 2; ++i) {
        const auto x = quantity_x + i * (p.width * .24f - 2 * margin - 32 * scale);
        strategy.amount_buttons[i] = {x, p.top + 6 * scale, 32 * scale, 30 * scale};
        draw_rect(x, p.top + 6 * scale, 32 * scale, 30 * scale, {36, 54, 72});
        label(i ? "+" : "−", x + 8 * scale, 8, 24 * scale, 19, ink);
    }
    label("Лотов   " + std::to_string(strategy.amount), quantity_x + 43 * scale, 11,
        p.width * .24f - 2 * margin - 80 * scale, 16, ink);
    const std::array<float, 5> stops{0.f, 0.23f, 0.49f, 0.76f, 1.f};
    constexpr unsigned fields = 3;
    const std::array<std::string, fields> headings{"Tab · Борт", "↑ ↓ · Откуда", "← → · Куда"};
    const auto& inventory = game.civilians().depots();
    const auto depot_label = [&](std::optional<std::uint32_t> id) {
        const auto it = id ? inventory.find(*id) : inventory.end();
        const auto* system = it == inventory.end() ? nullptr : simulation_state.map_system_for_beacon(it->second.beacon);
        return system ? system->name + " / №" + std::to_string(*id) : std::string{"Не выбран"};
    };
    const auto stock_label = [&](std::optional<std::uint32_t> id, bool source) -> std::string {
        const auto it = id ? inventory.find(*id) : inventory.end();
        if (it == inventory.end()) return "Нет данных";
        const auto& depot = it->second;
        if (source) return "Доступно: " + std::to_string(depot.stock - std::min(depot.stock, depot.reserved_out));
        if (depot.shortage()) return "Нужно: " + std::to_string(depot.shortage());
        const auto free = depot.capacity - std::min(depot.capacity, depot.stock);
        return "Свободно: " + std::to_string(free - std::min(free, depot.reserved_in));
    };
    const std::array<std::string, fields> values{
        strategy.ship ? "Борт №" + std::to_string(*strategy.ship) : "Нет доступных",
        depot_label(strategy.source), depot_label(strategy.destination)
    };
    const std::array<std::string, fields> details{
        strategy.ship && game.civilians().can_dispatch(*strategy.ship) ? "Можно отправить" : "Борт недоступен", stock_label(strategy.source, true), stock_label(strategy.destination, false)
    };
    for (unsigned i = 0; i < fields; ++i) {
        const float x = p.left + p.width * stops[i] + margin;
        const float width = p.width * (stops[i + 1] - stops[i]) - 2 * margin;
        if (i) draw_rect(x - margin, p.top + 38.0f * scale, 1.0f, 58.0f * scale, rule_color);
        label(headings[i], x, 35, width, 14, subdued);
        label(values[i], x, 55, width, 19, ink);
        label(details[i], x, 78, width, 14, subdued);
    }
    const float action_left = p.left + p.width * stops[3] + margin;
    const float action_width = p.left + p.width - margin - action_left;
    const auto* receipt = selected_strategy_receipt();
    const bool cancellable = receipt && game.civilians().can_cancel_delivery(receipt->id);
    const bool waiting = receipt && (receipt->status == sim::DeliveryStatus::Queued ||
        receipt->status == sim::DeliveryStatus::Reserved || receipt->status == sim::DeliveryStatus::InCargo);
    const bool has_draft = strategy.ship && strategy.source && strategy.destination &&
        (strategy.confirming || game.civilians().can_dispatch(*strategy.ship));
    if (action_width > 0) {
        draw_rect(action_left, p.top + 44.0f * scale, action_width, 42.0f * scale,
            cancellable || strategy.confirming ? amber : waiting || !has_draft ? rule_color : ink);
        label(cancellable ? "Del · Снять приказ" : waiting ? "В работе" : strategy.confirming ? "Подтвердить" : "Enter · Отправить",
            action_left + margin / 2.0f, 52, action_width - margin, 16, sf::Color(21, 24, 23));
    }

    std::string status = strategy.confirming ? "Подтвердите перевозку · лотов " + std::to_string(strategy.amount) + "   /   Esc отменяет" :
        "Tab   Флот     •     R   Рейсы     •     ЛКМ   Выбрать систему     •     [  ]   Количество";
    sf::Color status_color = strategy.confirming ? amber : subdued;
    if (receipt) {
        std::string state;
        switch (receipt->status) {
            case sim::DeliveryStatus::Queued: state = "Ожидает решения"; break;
            case sim::DeliveryStatus::Denied: state = "Отказ"; status_color = amber; break;
            case sim::DeliveryStatus::Reserved: state = "Принят · груз зарезервирован"; break;
            case sim::DeliveryStatus::InCargo: state = "Груз на борту"; break;
            case sim::DeliveryStatus::Delivered: state = "Доставлено"; break;
            case sim::DeliveryStatus::Cancelled: state = "Отменён"; status_color = amber; break;
            case sim::DeliveryStatus::Lost: state = "Груз потерян"; status_color = amber; break;
        }
        if (!strategy.confirming) {
            status = "№" + std::to_string(receipt->id) + " · " + state + " · лотов " + std::to_string(receipt->amount) +
                " · борт #" + std::to_string(receipt->ship) + " · " +
                depot_label(receipt->source) + " → " + depot_label(receipt->destination);
            if (!receipt->reason.empty()) status += " · " + receipt->reason;
        }
    }
    if (strategy.ship && !strategy.confirming) {
        const auto cancellation = strategy.cancellations.find(*strategy.ship);
        if (cancellation != strategy.cancellations.end()) {
            const auto* result = game.civilians().cancellation_receipt(cancellation->second);
            if (result && result->status == sim::CancellationStatus::Queued)
                status += " · Отмена ожидает тика";
            if (result && result->status == sim::CancellationStatus::Denied) {
                status += " · " + result->reason;
                status_color = amber;
            }
        }
    }
    if (!strategy.notice.empty() && !strategy.confirming) {
        status += " · " + strategy.notice;
        status_color = amber;
    }
    draw_rect(left, p.top + 103.f * scale, std::max(0.0f, wide), 1.0f, rule_color);
    label(status, left, 109, wide, 16, status_color);
}
