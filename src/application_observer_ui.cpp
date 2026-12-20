#include "app/Application.hpp"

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

std::string observed_action(const sim::CivilianInspection& record) {
    switch (record.refusal) {
        case sim::WarpIssue::GateClosed: return "Ворота закрыты";
        case sim::WarpIssue::AccessDenied: return "Нет пропуска";
        case sim::WarpIssue::InsufficientResources: return "Не хватает ресурсов";
        case sim::WarpIssue::DepartureChanged: return "Маяк вне зоны";
        case sim::WarpIssue::NoFeasibleRoute: return "Условия маршрута изменились";
        default: break;
    }
    if (record.observation != agents::ObservationStatus::Valid) return "Некорректные данные наблюдения";
    if (record.goal_status == agents::GoalStatus::SafeWait) return "Безопасное ожидание";
    if (!record.action) {
        if (record.last_plan == search::SearchStatus::BudgetExceeded) return "План уточняется";
        return "Нет активного действия";
    }
    switch (*record.action) {
        case agents::ActionKind::Travel: return "Перелёт или подлёт";
        case agents::ActionKind::Dock: return "Очередь или стыковка";
        case agents::ActionKind::Refuel: return "Заправка";
        case agents::ActionKind::Repair: return "Ремонт";
        case agents::ActionKind::Undock: return "Отстыковка";
        case agents::ActionKind::Load: return "Приём груза";
        case agents::ActionKind::Deliver: return "Выдача груза";
        case agents::ActionKind::Survey: return "Разведка";
        case agents::ActionKind::Approach: return "Подлёт к маяку";
    }
    return "Нет активного действия";
}

} // namespace

bool Application::handle_observer_key(sf::Keyboard::Key key) {
    if (key == sf::Keyboard::F6 || key == sf::Keyboard::F7) {
        const auto requested = key == sf::Keyboard::F6 ? ObserverMode::Sandbox : ObserverMode::Strategy;
        if (observer_mode == requested) {
            observer_mode = ObserverMode::Off;
            observed_ship.reset();
            return_to_ship();
        } else {
            observer_mode = requested;
            observed_ship = simulation_state.active_spacecraft_id_value();
            if (requested == ObserverMode::Sandbox) {
                return_to_ship();
                camera.enter_free_mode();
                update_observer_camera();
            } else {
                clear_route_preview();
                open_universe_map();
                refresh_strategy_draft();
            }
            strategy_confirming = false;
        }
        return true;
    }
    if (observer_mode == ObserverMode::Off) return false;
    if (key == sf::Keyboard::Escape || key == sf::Keyboard::Home) {
        if (observer_mode == ObserverMode::Strategy && strategy_confirming && key == sf::Keyboard::Escape) {
            strategy_confirming = false;
            return true;
        }
        strategy_confirming = false;
        observer_mode = ObserverMode::Off;
        observed_ship.reset();
        return_to_ship();
        return true;
    }
    if (observer_mode == ObserverMode::Strategy) return handle_strategy_key(key);
    if (observer_mode == ObserverMode::Sandbox && key == sf::Keyboard::Tab) {
        std::optional<std::uint32_t> first;
        std::optional<std::uint32_t> next;
        for (const auto& ship : simulation_state.spacecrafts()) {
            if (!ship.alive()) continue;
            if (!first || ship.id < *first) first = ship.id;
            if ((!observed_ship || ship.id > *observed_ship) && (!next || ship.id < *next)) next = ship.id;
        }
        observed_ship = next ? next : first;
        update_observer_camera();
    }
    return true; // Наблюдение не выдаёт игровых команд, включая Tab и F8.
}

bool Application::handle_observer_click(sf::Vector2i mouse) {
    if (observer_mode == ObserverMode::Off) return false;
    const auto point = sf::Vector2f(static_cast<float>(mouse.x), static_cast<float>(mouse.y));
    if (observer_mode == ObserverMode::Strategy) {
        if (handle_strategy_click(point)) return true;
        float closest = 28.0f * ui_scale();
        std::optional<std::uint32_t> target;
        if (strategic_map_level == StrategicMapLevel::Universe) {
            for (const auto& galaxy : simulation_state.universe().galaxies) {
                const auto p = interstellar_to_screen(galaxy.universe_position_ly) - point;
                const float distance = std::hypot(p.x, p.y);
                if (distance < closest) {
                    closest = distance;
                    target = galaxy.id;
                }
            }
            if (target) open_galaxy_map(*target);
        } else if (strategic_map_level == StrategicMapLevel::Galaxy) {
            if (const auto* galaxy = strategic_galaxy()) {
                for (const auto& system : galaxy->star_systems) {
                    const auto p = interstellar_to_screen(system.interstellar_position_ly) - point;
                    const float distance = std::hypot(p.x, p.y);
                    if (distance < closest) {
                        closest = distance;
                        target = system.id;
                    }
                }
            }
            if (target) open_system_map(*target);
        }
        return true;
    }
    const auto view = window.getSize();
    const auto width = std::min(36.0f * ui_scale(), static_cast<float>(view.x) * 0.08f);
    const auto threshold = width * width;
    float best = threshold;
    std::optional<std::uint32_t> chosen;
    for (const auto& ship : simulation_state.spacecrafts()) {
        if (!ship.physically_present_in(camera.viewed_system_id)) continue;
        const auto delta = world_to_screen(ship.body.position) - point;
        const float distance = delta.x * delta.x + delta.y * delta.y;
        if (distance < best || (distance == best && chosen && ship.id < *chosen)) {
            best = distance;
            chosen = ship.id;
        }
    }
    if (chosen) {
        observed_ship = chosen;
        update_observer_camera();
    }
    return true;
}

void Application::update_observer_camera() {
    if (observer_mode != ObserverMode::Sandbox || !observed_ship) return;
    const auto* ship = simulation_state.find_spacecraft(*observed_ship);
    if (!ship || !ship->physically_present()) return;
    camera.position = ship->body.position;
    camera.viewed_system_id = ship->current_system_id;
}

void Application::draw_observer_ui() {
    if (observer_mode == ObserverMode::Off || !font_loaded) return;
    const auto size = window.getSize();
    const float scale = std::min(ui_scale(), std::max(0.5f, size.x / 900.0f));
    const float left = 28.0f * scale;
    const float right = std::max(left, size.x - left);
    const auto line = [&](float x, float y, float end) {
        const sf::Vertex points[]{
            sf::Vertex({x, y}, rule_color),
            sf::Vertex({end, y}, rule_color)
        };
        window.draw(points, 2, sf::Lines);
    };
    const auto at = [&](const std::string& text, float x, float y, float pixels, sf::Color color) {
        draw_text(text, x, y * scale, pixels * scale, color);
    };
    const char* title = observer_mode == ObserverMode::Sandbox ? "Наблюдение" : "Стратегический обзор";
    at("NEXUS / " + std::string(title), left, 15, 21, ink);
    at(observer_mode == ObserverMode::Sandbox ? "Только просмотр  ·  Esc полёт" : "Esc  ·  полёт",
       std::max(left, right - 242.0f * scale), 20, 15, subdued);
    line(left, 56.0f * scale, right);
    if (observer_mode == ObserverMode::Strategy) {
        draw_strategy_orders();
        return;
    }

    const auto* target = observed_ship ? simulation_state.find_spacecraft(*observed_ship) : nullptr;
    if (!target || !target->alive()) {
        at("Нет наблюдаемого корабля  ·  Tab выбрать", left, 70, 19, subdued);
        return;
    }
    at("Борт " + std::to_string(target->id), left, 69, 25, ink);
    at("Tab следующий  ·  клик по кораблю", left, 105, 15, subdued);

    if (target->warp_drive.state == sim::WarpState::Transit) {
        const auto& warp = target->warp_drive;
        const auto message = warp.issue == sim::WarpIssue::WaitingExit
            ? "Борт ожидает безопасного выхода"
            : "Транзит · " + fixed(100.0 * warp.transit_progress_at(simulation_state.tick()), 0) + "%";
        at(message, left, 134, 19, amber);
    } else if (const auto* system = simulation_state.find_star_system(target->current_system_id)) {
        at(system->name, left, 132, 19, ink);
    }

    const float panel_width = std::min(340.0f * scale, (right - left) * 0.46f);
    if (panel_width < 130.0f * scale || size.y < 350.0f * scale) return;
    const float panel_x = right - panel_width;
    const auto snapshot = civilian_agents ? civilian_agents->inspection(target->id) : std::nullopt;
    sf::RectangleShape panel({panel_width, 224.0f * scale});
    panel.setPosition(panel_x, 66.0f * scale);
    panel.setFillColor(sf::Color(21, 24, 23, 240));
    window.draw(panel);
    const float inset = panel_x + 14.0f * scale;
    at("События борта", inset, 78, 18, ink);
    line(inset, 110.0f * scale, right - 14.0f * scale);
    if (!snapshot) {
        at("Нет журнала агента", inset, 125, 15, subdued);
        return;
    }
    const auto role = snapshot->role == agents::Role::Cargo ? "Грузовой" : "Разведчик";
    at(role + std::string(snapshot->owner == agents::Controller::Player ? " · игрок" : " · агент"),
        inset, 122, 15, subdued);

    std::string latest;
    unsigned shown = 0;
    for (auto it = civilian_agents->trace().rbegin(); it != civilian_agents->trace().rend() && shown < 4; ++it) {
        if (it->state.ship != target->id) continue;
        const auto message = observed_action(it->state);
        if (message == latest) continue;
        const auto seconds = it->tick / travel::ticks_per_second;
        at(std::to_string(seconds) + "с  " + message, inset, 150 + shown * 27, 15,
           it->state.refusal == sim::WarpIssue::None ? ink : amber);
        latest = message;
        ++shown;
    }
    if (shown == 0) at(observed_action(*snapshot), inset, 150, 15, ink);
}

sf::FloatRect Application::strategy_panel_bounds() const {
    const auto size = window.getSize();
    const float scale = std::min(ui_scale(), std::max(0.55f, size.x / 1040.0f));
    const float margin = 28.0f * scale;
    const float height = std::min(142.0f * scale, static_cast<float>(size.y));
    return {margin, std::max(0.0f, size.y - height - margin),
        std::max(0.0f, size.x - 2.0f * margin), height};
}

void Application::refresh_strategy_draft() {
    if (!civilian_agents || !civilian_agents->strategy_faction()) return;
    if (!strategy_ship || !civilian_agents->can_view_dispatch(*strategy_ship)) {
        strategy_ship.reset();
        for (const auto& ship : simulation_state.spacecrafts()) {
            if (civilian_agents->can_view_dispatch(ship.id) && (!strategy_ship || ship.id < *strategy_ship))
                strategy_ship = ship.id;
        }
    }
    const auto& depots = civilian_agents->depots();
    if (!strategy_source || !depots.contains(*strategy_source)) {
        strategy_source.reset();
        const auto stocked = std::find_if(depots.begin(), depots.end(), [](const auto& entry) {
            return entry.second.stock > entry.second.reserved_out;
        });
        if (stocked != depots.end()) strategy_source = stocked->first;
        else if (!depots.empty()) strategy_source = depots.begin()->first;
    }
    if (!strategy_destination || !depots.contains(*strategy_destination) ||
        strategy_destination == strategy_source) {
        strategy_destination.reset();
        for (const auto& [beacon, depot] : depots) {
            if (beacon != strategy_source) {
                strategy_destination = beacon;
                break;
            }
        }
    }
}

void Application::cycle_strategy_field(unsigned field, int direction) {
    if (!civilian_agents || !civilian_agents->strategy_faction()) return;
    std::vector<std::uint32_t> options;
    if (field == 0) {
        for (const auto& ship : simulation_state.spacecrafts())
            if (civilian_agents->can_view_dispatch(ship.id)) options.push_back(ship.id);
        std::sort(options.begin(), options.end());
    } else {
        for (const auto& [beacon, stock] : civilian_agents->depots())
            if (field == 1 || beacon != strategy_source) options.push_back(beacon);
    }
    if (options.empty()) return;
    auto& selected = field == 0 ? strategy_ship : field == 1 ? strategy_source : strategy_destination;
    const auto previous = selected ? std::find(options.begin(), options.end(), *selected) : options.end();
    if (previous == options.end()) selected = options.front();
    else if (direction < 0) selected = previous == options.begin() ? options.back() : *std::prev(previous);
    else selected = std::next(previous) == options.end() ? options.front() : *std::next(previous);
    strategy_confirming = false;
    strategy_notice.clear();
    refresh_strategy_draft();
}

const sim::DeliveryOrder* Application::selected_strategy_receipt() const {
    if (!civilian_agents || !strategy_ship || !civilian_agents->can_view_dispatch(*strategy_ship))
        return nullptr;
    const auto found = strategy_orders.find(*strategy_ship);
    return found == strategy_orders.end() ? nullptr : civilian_agents->delivery_order(found->second);
}

void Application::confirm_strategy_order() {
    if (!civilian_agents || !civilian_agents->strategy_faction()) return;
    if (const auto* saved = selected_strategy_receipt();
        saved && (saved->status == sim::DeliveryStatus::Queued ||
                  saved->status == sim::DeliveryStatus::Reserved ||
                  saved->status == sim::DeliveryStatus::InCargo)) {
        strategy_notice = "У выбранного борта уже есть приказ";
        return;
    }
    if (!strategy_ship || !strategy_source || !strategy_destination) {
        strategy_confirming = false;
        strategy_notice = "Выберите борт и два склада";
        return;
    }
    if (!strategy_confirming && !civilian_agents->can_dispatch(*strategy_ship)) {
        strategy_notice = "Борт недоступен для нового приказа";
        return;
    }
    if (!strategy_confirming) {
        strategy_confirming = true;
        strategy_notice.clear();
        return;
    }
    // Не пересобираем подтверждённый черновик: при изменении мира домен вернёт отказ.
    const auto ship = *strategy_ship;
    strategy_orders[ship] = civilian_agents->submit_delivery(ship, *strategy_source,
                                                             *strategy_destination, 1);
    strategy_cancellations.erase(ship);
    strategy_confirming = false;
    strategy_notice.clear();
}

void Application::cancel_strategy_order() {
    if (strategy_confirming) {
        strategy_confirming = false;
        return;
    }
    const auto* receipt = selected_strategy_receipt();
    if (!receipt || !strategy_ship) return;
    if (civilian_agents->can_cancel_delivery(receipt->id)) {
        if (const auto pending = strategy_cancellations.find(*strategy_ship);
            pending != strategy_cancellations.end() &&
            civilian_agents->cancellation_receipt(pending->second)->status == sim::CancellationStatus::Queued)
            return;
        strategy_cancellations[*strategy_ship] = civilian_agents->cancel_delivery(receipt->id);
        strategy_notice.clear();
    } else if (receipt->status == sim::DeliveryStatus::InCargo) {
        strategy_notice = "Груз уже на борту: отмена недоступна";
    }
}

bool Application::handle_strategy_key(sf::Keyboard::Key key) {
    switch (key) {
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
                 civilian_agents->can_cancel_delivery(receipt->id)) cancel_strategy_order();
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
    draw_rect(p.left, p.top, p.width, p.height, sf::Color(21, 24, 23, 249));
    draw_rect(p.left, p.top, p.width, 1.0f, rule_color);
    const float margin = 14.0f * scale;
    const float left = p.left + margin;
    const auto wide = p.width - 2 * margin;
    if (!civilian_agents || !civilian_agents->strategy_faction()) {
        label("Логистика недоступна · только обзор", left, 14, wide, 20, ink);
        label("Откройте логистическую сессию, чтобы выдать распоряжение", left, 44, wide, 16, subdued);
        return;
    }
    const auto faction = *civilian_agents->strategy_faction();
    label("Логистика  /  фракция " + std::to_string(faction), left, 8, wide, 19, ink);
    const std::array<float, 5> stops{0.f, 0.23f, 0.49f, 0.76f, 1.f};
    constexpr unsigned fields = 3;
    const std::array<std::string, fields> headings{"Tab · Борт", "↑ ↓ · Откуда", "← → · Куда"};
    const auto depot_label = [&](std::optional<std::uint32_t> beacon) {
        return beacon ? beacon_short_name(*beacon) : std::string{"Не выбран"};
    };
    const auto stock_label = [&](std::optional<std::uint32_t> beacon, bool source) -> std::string {
        const auto& depots = civilian_agents->depots();
        const auto it = beacon ? depots.find(*beacon) : depots.end();
        if (it == depots.end()) return "Нет данных";
        const auto& depot = it->second;
        if (source) return "Доступно: " + std::to_string(depot.stock - std::min(depot.stock, depot.reserved_out));
        const auto free = depot.capacity - std::min(depot.capacity, depot.stock);
        return "Свободно: " + std::to_string(free - std::min(free, depot.reserved_in));
    };
    const std::array<std::string, fields> values{
        strategy_ship ? "Грузовой #" + std::to_string(*strategy_ship) : "Нет доступных",
        depot_label(strategy_source), depot_label(strategy_destination)
    };
    const std::array<std::string, fields> details{
        "Без передачи управления", stock_label(strategy_source, true), stock_label(strategy_destination, false)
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
    const bool cancellable = receipt && civilian_agents->can_cancel_delivery(receipt->id);
    const bool waiting = receipt && (receipt->status == sim::DeliveryStatus::Queued ||
        receipt->status == sim::DeliveryStatus::Reserved || receipt->status == sim::DeliveryStatus::InCargo);
    const bool has_draft = strategy_ship && strategy_source && strategy_destination &&
        (strategy_confirming || civilian_agents->can_dispatch(*strategy_ship));
    if (action_width > 0) {
        draw_rect(action_left, p.top + 44.0f * scale, action_width, 42.0f * scale,
            cancellable || strategy_confirming ? amber : waiting || !has_draft ? rule_color : ink);
        label(cancellable ? "Del · Снять приказ" : waiting ? "В работе" : strategy_confirming ? "Подтвердить 1 лот" : "Enter · Отправить 1 лот",
            action_left + margin / 2.0f, 52, action_width - margin, 16, sf::Color(21, 24, 23));
    }

    std::string status = strategy_confirming ? "Подтвердите отправку одного грузового лота. Esc отменяет." :
        "Выберите борт и склады · отправка не меняет управление";
    sf::Color status_color = strategy_confirming ? amber : subdued;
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
        if (!strategy_confirming) {
            status = "№" + std::to_string(receipt->id) + " · " + state +
                " · борт #" + std::to_string(receipt->ship) + " · " +
                depot_label(receipt->source) + " → " + depot_label(receipt->destination);
            if (!receipt->reason.empty()) status += " · " + receipt->reason;
        }
    }
    if (strategy_ship && !strategy_confirming) {
        const auto cancellation = strategy_cancellations.find(*strategy_ship);
        if (cancellation != strategy_cancellations.end()) {
            const auto* result = civilian_agents->cancellation_receipt(cancellation->second);
            if (result && result->status == sim::CancellationStatus::Queued)
                status += " · Отмена ожидает тика";
            if (result && result->status == sim::CancellationStatus::Denied) {
                status += " · " + result->reason;
                status_color = amber;
            }
        }
    }
    if (!strategy_notice.empty() && !strategy_confirming) {
        status += " · " + strategy_notice;
        status_color = amber;
    }
    draw_rect(left, p.top + 103.f * scale, std::max(0.0f, wide), 1.0f, rule_color);
    label(status, left, 109, wide, 16, status_color);
}
