#include "app/application.hpp"
#include "app/view_model.hpp"
#include "sim/agents/agent_simulation.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace {

const sf::Color ink(238, 233, 218);
const sf::Color muted(165, 178, 189);
const sf::Color amber(241, 178, 101);
const sf::Color rule(63, 76, 91);
const sf::Color surface(13, 20, 31, 241);
const sf::Color success(119, 196, 177);

std::string clock_text(travel::Tick tick) {
    const auto seconds = tick / travel::ticks_per_second;
    const auto digits = [](auto n) { return (n < 10 ? "0" : "") + std::to_string(n); };
    return digits(seconds / 3600) + ":" + digits(seconds / 60 % 60) + ":" + digits(seconds % 60);
}

const char* goal_name(const sim::AgentActivity& agent) {
    using agents::ActionKind;
    if (agent.owner == agents::Controller::Player) return "Управление пилота";
    if (agent.idle && !agent.maintenance) {
        if (agent.collision) return "Избежать столкновения";
        if (agent.mandatory) return "Найти доступный сервис";
        return "Дежурство на орбите";
    }
    if (!agent.goal) return agent.maintenance ? "Пройти обслуживание" : "Ожидание задания";
    switch (*agent.goal) {
        case ActionKind::Survey: return "Исследовать систему";
        case ActionKind::Deliver: return "Доставить груз";
        case ActionKind::Arrive: return "Прибыть в порт";
        case ActionKind::Repair: return "Выполнить ремонт";
        case ActionKind::Refuel: return "Заправиться";
        default: return app::action_label(*agent.goal);
    }
}

struct ObserverCanvas {
    sf::RenderWindow& window;
    const sf::Font& font;
    float scale;

    void box(float x, float y, float w, float h, sf::Color color) const {
        sf::RectangleShape shape({w * scale, std::max(1.f, h * scale)});
        shape.setPosition(std::round(x * scale), std::round(y * scale));
        shape.setFillColor(color);
        window.draw(shape);
    }

    void label(const std::string& value, float x, float y, float pixels, sf::Color color,
               float limit, float align = 0.f) const {
        if (value.empty() || limit <= 0) return;
        sf::Text text(sf::String::fromUtf8(value.begin(), value.end()), font, std::max(1u, static_cast<unsigned>(std::round(pixels * scale))));
        if (text.getLocalBounds().width > limit * scale) {
            auto line = text.getString();
            const auto ellipsis = sf::String(static_cast<sf::Uint32>(0x2026));
            std::size_t n = line.getSize();
            while (n && text.findCharacterPos(n).x > (limit - pixels) * scale) --n;
            text.setString(line.substring(0, n) + ellipsis);
        }
        const float shift = align * (limit * scale - text.getLocalBounds().width);
        text.setPosition(std::round(x * scale + shift), std::round(y * scale));
        text.setFillColor(color);
        window.draw(text);
    }

    void draw_roster(app::AgentRoster& roster, std::optional<std::uint32_t> watched, bool dispatch) const;
};

void ObserverCanvas::draw_roster(app::AgentRoster& roster, std::optional<std::uint32_t> watched, bool dispatch) const {
    const auto mouse = sf::Vector2f(sf::Mouse::getPosition(window));
    const auto rect = [&](float x, float y, float w, float h) {
        return sf::FloatRect(x * scale, y * scale, w * scale, h * scale);
    };
    const float width = std::min(window.getSize().x / scale - 64, 1120.f);
    const float left = (window.getSize().x / scale - width) / 2;
    const float right = left + width;
    constexpr float top = 80, pad = 24, rows_y = top + 164, row_h = 40;
    const float x = left + pad;
    const float inner = width - 2 * pad;
    roster.capacity = static_cast<std::size_t>(std::max(1.f, std::floor(
        (window.getSize().y / scale - rows_y - 76) / row_h)));
    roster.move(0);
    const float list_h = row_h * roster.capacity;
    const float bottom = rows_y + list_h;

    box(left, top, width, bottom - top + 52, surface);
    box(left, top, width, 1, rule);
    label(dispatch ? "Флот" : "Агенты", x, top + 14, 24, ink, 100);
    label(std::to_string(roster.rows.size()) + " из " + std::to_string(roster.total),
          x + 110, top + 22, 15, muted, 240);
    roster.close = rect(right - 60, top + 10, 48, 40);
    label("×", right - 60, top + 9, 26, roster.close.contains(mouse) ? amber : muted, 48, 0.5f);

    constexpr float search_y = top + 62, field_h = 38;
    constexpr std::array<const char*, 7> names{"За работой", "Все", "Транзит", "Уклонение", "Свободны", "Рейсы", "Станции"};
    constexpr std::array<float, 7> widths{114, 60, 92, 113, 109, 78, 96};
    const float field_w = inner - (dispatch ? 682 : 604);
    box(x, search_y, field_w, field_h, {23, 34, 48});
    box(x, search_y + field_h - 1, field_w, 1, amber);
    sf::CircleShape lens(6 * scale, 24);
    lens.setFillColor(sf::Color::Transparent);
    lens.setOutlineColor(muted);
    lens.setOutlineThickness(1.5f * scale);
    lens.setPosition({(x + 12) * scale, (search_y + 11) * scale});
    window.draw(lens);
    sf::RectangleShape handle({8 * scale, 1.6f * scale});
    handle.setPosition({(x + 22) * scale, (search_y + 22) * scale});
    handle.setRotation(45);
    handle.setFillColor(muted);
    window.draw(handle);
    roster.clear = {};
    if (roster.query.getSize() == 0) {
        label(field_w < 385 ? "Поиск по списку" : "Название, тип, место или действие",
              x + 39, search_y + 8, 15, muted, field_w - 47);
    } else {
        roster.clear = rect(x + field_w - 36, search_y, 36, field_h);
        auto tail = roster.query;
        sf::Text text(tail, font, static_cast<unsigned>(std::max(1.f, std::round(15 * scale))));
        while (tail.getSize() && text.getLocalBounds().width > (field_w - 92) * scale) {
            tail.erase(0);
            text.setString(tail);
        }
        label(app::as_utf8(tail) + "|", x + 39, search_y + 8, 15, ink, field_w - 76);
        label("×", x + field_w - 36, search_y + 4, 20, roster.clear.contains(mouse) ? amber : muted, 36, 0.5f);
    }

    auto fx = x + field_w + 20;
    for (std::size_t i = 0; i < names.size(); ++i) {
        if (!dispatch && i == 5) continue;
        const auto w = widths[i];
        roster.filters[i] = rect(fx, search_y, w, field_h);
        const bool active = static_cast<std::size_t>(roster.filter) == i;
        const bool hover = roster.filters[i].contains(mouse);
        box(fx, search_y, w, field_h, active ? sf::Color(64, 48, 34) :
            hover ? sf::Color(35, 48, 65) : sf::Color(21, 31, 44));
        if (active) box(fx, search_y + field_h - 2, w, 2, amber);
        label(names[i], fx, search_y + 8, 15, active ? amber : hover ? ink : muted, w, 0.5f);
        fx += w;
    }

    const std::array<float, 5> column{x, x + inner * .26f, x + inner * .49f, x + inner * .76f, x + inner};
    const bool stations = roster.filter == app::AgentRoster::Filter::Stations;
    const bool deliveries = roster.filter == app::AgentRoster::Filter::Deliveries;
    const std::array<const char*, 4> titles = deliveries
        ? std::array{"Приказ / Борт", "Тип", "Маршрут", "Лоты / Статус"}
        : std::array{stations ? "Станция" : "Название борта", "Тип", "Местоположение", "Что делает"};
    for (std::size_t i = 0; i < titles.size(); ++i) {
        label(titles[i], column[i], rows_y - 33, 14, muted, column[i + 1] - column[i]);
    }
    box(x, rows_y - 1, inner, 1, rule);
    roster.list = rect(x - 10, rows_y, inner + 16, list_h);
    const auto end = std::min(roster.rows.size(), roster.first + roster.capacity);
    for (std::size_t index = roster.first; index < end; ++index) {
        const auto& row = roster.rows[index];
        const float y = rows_y + (index - roster.first) * row_h;
        const bool current = watched == row.id;
        const bool hover = rect(x - 10, y, inner + 16, row_h).contains(mouse);
        const bool focus = index == roster.cursor;
        if (hover || focus) {
            box(x - 10, y, inner + 16, row_h, hover ? sf::Color(43, 53, 65) : sf::Color(29, 42, 57));
            box(x - 10, y + 4, 3, row_h - 8, amber);
        }
        box(x, y + row_h - 1, inner, 1, {34, 45, 59});
        label(row.name, x, y + 9, 16, current ? amber : ink, column[1] - x - 12);
        label(row.role, column[1], y + 10, 15, muted, column[2] - column[1] - 8);
        label(row.location, column[2], y + 10, 15, ink, column[3] - column[2] - 10);
        label(row.action, column[3], y + 10, 15, row.alert ? amber : row.transit ? success : ink,
              column[4] - column[3]);
    }
    roster.scroll = {};
    if (roster.rows.size() > roster.capacity) {
        roster.scroll = rect(right - 18, rows_y, 18, list_h);
        const auto thumb = std::max(24.f, list_h * roster.capacity / roster.rows.size());
        const auto offset = (list_h - thumb) * roster.first / (roster.rows.size() - roster.capacity);
        box(right - 11, rows_y, 3, list_h, rule);
        box(right - 11, rows_y + offset, 3, thumb, roster.scroll.contains(mouse) ? amber : muted);
    } else if (roster.rows.empty()) {
        label(roster.total ? "Нет совпадений" : "Нет агентов под управлением ИИ",
              x, rows_y + list_h / 2 - 30, 20, ink, inner, 0.5f);
        if (roster.total) label("Измените запрос или выберите другой фильтр",
                                x, rows_y + list_h / 2 + 5, 15, muted, inner, 0.5f);
    }
    box(x, bottom, inner, 1, rule);
    label(dispatch && !stations ? "Клик или Enter   Выбрать борт      F6   Наблюдать      ↑ ↓   Выбор" : "Клик или Enter   Наблюдать      ↑ ↓   Выбор      PgUp / PgDn   Страница", x, bottom + 15, 14, muted, inner - 150);
    if (end) label(std::to_string(roster.first + 1) + "–" + std::to_string(end) + " / " +
                   std::to_string(roster.rows.size()), x + inner - 150, bottom + 15, 14, muted, 150, 1);
}

} // namespace

void Application::draw_observer_ui() {
    if (observer_mode == ObserverMode::Off || !font_loaded) return;
    const auto size = window.getSize();
    const bool sandbox = observer_mode == ObserverMode::Sandbox;
    const float scale = sandbox
        ? std::min({ui_scale(), size.x / 900.f, size.y / 575.f})
        : std::min(ui_scale(), std::max(0.5f, size.x / 900.0f));
    if (scale <= 0) return;
    const float width = size.x / scale;
    const float height = size.y / scale;
    const ObserverCanvas ui{window, font, scale};
    ui.label(sandbox ? "NEXUS / Наблюдение" : "NEXUS / Стратегический обзор", 28, 15, 21, ink, 360);
    std::string hint = "Esc  ·  полёт";
    if (sandbox) {
        const auto speed = time_warp_values[time_warp_index];
        const auto state = paused ? "Пауза" : speed == 1 ? std::string("Только просмотр")
                                                         : "×" + fixed(speed, speed < 1 ? 2 : 0);
        hint = roster.open ? "Tab / Esc   Закрыть список" : state + "  ·  Esc полёт";
    }
    if (weather_editor.open) hint = "Esc  ·  закрыть эксперимент";
    ui.label(hint, width - 273, 20, 15, muted, 245, 1);
    ui.box(28, 56, width - 56, 1, rule);
    if (!sandbox && !roster.open) {
        if (weather_editor.open) return;
        draw_strategy_orders();
        const auto* system = strategy.inspected_system ? simulation_state.map_system(*strategy.inspected_system) : nullptr;
        if (!system || strategic_map_level != StrategicMapLevel::Galaxy ||
            simulation_state.map_galaxy_for_system(system->id) != strategic_galaxy()) return;
        const auto& depots = game.civilians().depots();
        const auto depot_id = inspected_depot();
        const auto found = depot_id ? depots.find(*depot_id) : depots.end();
        const bool settled = found != depots.end();
        const float w = std::min(280.f, width * .26f);
        const float x = width - 28 - w;
        const float y = 76;
        const float h = settled ? 402 : 176;
        if ((y + h + 53) * scale > strategy_panel_bounds().top) return;
        strategy.inspector = {x * scale, y * scale, w * scale, h * scale};
        ui.box(x, y, w, h, surface);
        ui.box(x, y, w, 2, success);
        ui.label(system->name, x + 16, y + 13, 23, ink, w - 32);
        const auto stores = system_depots();
        const auto planets = std::ranges::count(system->celestial_bodies, sim::CelestialBodyType::Planet, [](const auto& body) { return body.type; });
        const auto moons = std::ranges::count(system->celestial_bodies, sim::CelestialBodyType::Satellite, [](const auto& body) { return body.type; });
        ui.label("Планеты " + std::to_string(planets) + "   Спутники " + std::to_string(moons) +
            "   Узлы " + std::to_string(system->navigation_beacons.size()), x + 16, y + 46, 14, muted, w - 32);
        if (!settled) ui.label("Нет складов", x + 16, y + 82, 16, muted, w - 32);
        const auto button = [&](unsigned index, const char* text, float top, float dx, float width) {
            const sf::FloatRect bounds{(x + dx) * scale, (y + top) * scale, width * scale, 34 * scale};
            strategy.system_actions[index] = bounds;
            const bool hover = bounds.contains(sf::Vector2f(sf::Mouse::getPosition(window)));
            ui.box(x + dx, y + top, width, 34, hover ? sf::Color(52, 72, 90) : sf::Color(32, 47, 64));
            ui.label(text, x + dx, y + top + 7, 15, ink, width, .5f);
        };
        if (settled) {
            const auto& depot = found->second;
            const auto current = std::ranges::find(stores, *depot_id) - stores.begin();
            if (stores.size() > 1) {
                button(4, "<", 72, 16, 30);
                button(5, ">", 72, w - 46, 30);
            }
            ui.label("Станция №" + std::to_string(depot.station) + "   " + std::to_string(current + 1) +
                "/" + std::to_string(stores.size()), x + 49, y + 80, 16, amber, w - 98, .5f);
            const auto* anchor = simulation_state.map_beacon(depot.beacon);
            const auto* body = anchor ? sim::find_celestial_body(*system, anchor->parent_body_id) : nullptr;
            ui.label("Склад №" + std::to_string(*depot_id) + (body ? " · " + body->name : ""),
                x + 16, y + 111, 14, muted, w - 32);
            const auto row = [&](int line, const char* name, const std::string& value, sf::Color color) {
                ui.label(name, x + 16, y + 138 + line * 24, 15, muted, w - 105);
                ui.label(value, x + w - 99, y + 138 + line * 24, 15, color, 83, 1);
            };
            row(0, "На складе", std::to_string(depot.stock) + " / " + std::to_string(depot.capacity), ink);
            row(1, "К отгрузке", std::to_string(depot.reserved_out), ink);
            row(2, "Ожидается", std::to_string(depot.reserved_in), success);
            row(3, "Норма склада", std::to_string(depot.desired), ink);
            row(4, "Дефицит", std::to_string(depot.shortage()), depot.shortage() ? amber : success);
            button(0, "Откуда", 267, 16, w / 2 - 20);
            button(1, "Куда", 267, w / 2 + 4, w / 2 - 20);
            if (simulation_state.find_station(depot.station))
                button(3, "Следить за станцией", 310, 16, w - 32);
        }
        button(2, "V   К системе", h - 49, 16, w - 32);
        return;
    }

    observer_panel = agent_panel = {};
    if (roster.open) {
        if (roster.refresh_at == 0 || (!paused && visual_time >= roster.refresh_at)) refresh_roster();
        ui.draw_roster(roster, sandbox ? observed_object : strategy.ship, !sandbox);
        return;
    }
    if (const auto* station = observed_object ? simulation_state.find_station(*observed_object) : nullptr) {
        draw_station_observer(*station, scale);
        return;
    }
    const auto* ship = observed_object ? simulation_state.find_spacecraft(*observed_object) : nullptr;
    if (!ship || !ship->alive()) {
        ui.label("Свободная камера  ·  Tab выбрать", 28, 74, 18, muted, 460);
        return;
    }
    const auto agent = game.civilians().activity(ship->id);
    const auto flight = app::warp_presentation(ship->warp_drive, simulation_state.tick());
    const auto& trip = ship->warp_drive.execution.route.expedition;
    const bool exploring = trip && agent && agent->role == agents::Role::Scout;
    const auto* goal = exploring ? simulation_state.map_system(trip->destination) :
        agent && agent->goal_beacon && agent->owner == agents::Controller::Agent
            ? simulation_state.map_system_for_beacon(*agent->goal_beacon) : nullptr;
    const bool pilot = agent ? agent->owner == agents::Controller::Player
                             : ship->id == simulation_state.active_spacecraft_id_value();

    constexpr float top = 74, left = 28, pad = 18, x = left + pad;
    const float panel_width = std::min(324.f, width * 0.32f);
    const float inner = panel_width - 2 * pad;
    const float right = width - left - panel_width;
    const bool reserve = !agent && !pilot && game.civilians().can_dispatch(ship->id);
    const bool cargo = ship->cargo_capacity_lots > 0;
    const float cargo_y = flight.remote() ? (flight.waiting_exit() ? 214 : 190) : 164;
    const float goal_y = cargo_y + (cargo ? 45 : 0);
    const bool alert = agent && !pilot && agent->collision.has_value();
    const bool decision = agent && !pilot;
    const float plan_y = goal_y + (goal ? 130 : 70) + (decision ? 32 : 0);
    const float row_y = plan_y + 38;
    const std::size_t count = decision && (!agent->idle || agent->maintenance) ? agent->steps.size() : 0;
    const auto capacity = static_cast<std::size_t>(std::max(1.f, std::floor((height - top - row_y - 76) / 32)));
    const auto rows = std::min(std::max<std::size_t>(1, count), capacity);
    const auto footer = row_y + 32 * rows + 12;
    const auto panel = [&](float start, float h) {
        ui.box(start, top, panel_width, h, surface);
        ui.box(start, top, panel_width, 1, rule);
        return sf::FloatRect(start * scale, top * scale, panel_width * scale, h * scale);
    };
    observer_panel = panel(left, footer + 44);
    const auto field = [&](const std::string& title, const std::string& value, float y) {
        ui.label(title, x, top + y, 14, muted, inner);
        ui.label(value, x, top + y + 21, 17, ink, inner);
    };
    const auto title = (ship->name.empty() ? std::string("Борт") : ship->name) + " №" + std::to_string(ship->id);
    ui.label(title, x, top + 12, 21, ink, inner);
    ui.label(pilot ? "Пилотируемый" : agent && agent->idle && !exploring ? "Гражданский экипаж" :
          agent ? std::string("Роль · ") + app::role_name(agent->role) :
          reserve ? "Резерв флота" : "Без назначенной роли",
          x, top + 47, 15, amber, inner);
    ui.box(x, top + 82, inner, 1, rule);

    if (flight.remote()) {
        const auto [from, to] = app::transit_points(simulation_state, ship->warp_drive.execution);
        const float centre = x + inner / 2;
        const float side = inner / 2 - 43;
        const auto delay = ship->warp_drive.execution.delay_ticks;
        const auto storm = ship->warp_drive.execution.entry_storm;
        auto header = storm > 0 ? "Шторм при входе · " + fixed(storm * 100, 0) + "%" :
            delay ? std::string("Помехи в варпе") : std::string("Транзит");
        if (delay) header += " · +" + fixed(double(delay) / travel::ticks_per_second, 2) + " с";
        ui.label(header, x, top + 98, 14, delay || storm > 0 ? amber : muted, inner);
        ui.label(from, x, top + 136, 16, ink, side);
        ui.label(to, centre + 43, top + 136, 16, ink, side, 1);
        ui.label(fixed(flight.progress * 100, 0) + "%", centre - 35, top + 119, 15, amber, 70, 0.5f);
        ui.box(centre - 32, top + 147, 63, 1, amber);
        sf::ConvexShape arrow(3);
        arrow.setPoint(0, {(centre + 26) * scale, (top + 143) * scale});
        arrow.setPoint(1, {(centre + 34) * scale, (top + 147.5f) * scale});
        arrow.setPoint(2, {(centre + 26) * scale, (top + 152) * scale});
        arrow.setFillColor(amber);
        window.draw(arrow);
        if (flight.waiting_exit()) ui.label("Ожидание безопасного выхода", x, top + 170, 15, amber, inner);
    } else {
        const auto* system = simulation_state.map_system(ship->current_system_id);
        field("Текущее местоположение", system ? system->name : "Неизвестно", 98);
    }

    if (cargo) {
        const auto amount = std::to_string(ship->cargo_lots) + " / " +
            std::to_string(ship->cargo_capacity_lots) + " лот.";
        ui.label("Груз на борту", x, top + cargo_y, 14, muted, inner * .54f);
        ui.label(amount, x + inner * .54f, top + cargo_y - 2, 16, ink, inner * .46f, 1);
        ui.box(x, top + cargo_y + 25, inner, 3, rule);
        const auto fill = std::min(1.f, float(ship->cargo_lots) / float(ship->cargo_capacity_lots));
        if (fill > 0) ui.box(x, top + cargo_y + 25, inner * fill, 3, success);
    }
    field("Цель", exploring && goal ? (goal->navigation_beacons.empty() ? "Разведка системы" : "Возврат в порт") :
        agent ? goal_name(*agent) : pilot ? "Управление пилота" :
        reserve ? "Ожидает заявку на перевозку" : "Нет задания", goal_y);
    if (goal) field("Местоположение цели", goal->name, goal_y + 60);
    if (alert) {
        const auto& risk = *agent->collision;
        const std::string warning = risk.maneuvering ? "Уклонение" : "Нет тяги для уклонения";
        ui.label("P0 · " + warning + " · №" + std::to_string(risk.obstacle), x, top + plan_y - 43, 15, amber, inner);
    } else if (decision) {
        auto label = std::string(exploring && !agent->mandatory ? "Свободная экспедиция" : app::decision_label(*agent));
        if (agent->need == sim::CrewNeed::Fuel && (agent->maintenance || agent->mandatory))
            label += " · " + fixed(ship->fuel_mass, 0) + " кг";
        if (agent->need == sim::CrewNeed::Repair && ship->maximum_hit_points > 0)
            label += " · " + fixed(ship->hit_points * 100 / ship->maximum_hit_points, 0) + "%";
        ui.label(label, x, top + plan_y - 43, 15, agent->mandatory || agent->weather_wait ? amber : muted, inner);
    }
    ui.box(x, top + plan_y - 12, inner, 1, rule);
    ui.label("План действий", x, top + plan_y, 17, ink, inner);
    if (count > rows) ui.label("PgUp / PgDn", x, top + plan_y + 3, 12, muted, inner, 1);
    if (count == 0) {
        plan_offset.reset();
        const bool waiting = decision && (!agent->idle || agent->maintenance);
        ui.label(exploring ? "Свободный переход" : waiting ? "Ожидание плана" : decision ? "Контроль обстановки" : "Нет активного плана", x, top + row_y + 5, 15, muted, inner);
    } else {
        const auto cursor = agent->cursor;
        if (count <= rows || cursor != last_plan_cursor) plan_offset.reset();
        const auto first = std::min(plan_offset.value_or(cursor > rows / 2 ? cursor - rows / 2 : 0), count - rows);
        last_plan_cursor = cursor;
        plan_offset = first;
        for (std::size_t i = first; i < first + rows; ++i) {
            const float y = top + row_y + 32 * (i - first);
            const bool active = i == cursor && !alert;
            if (active) {
                ui.box(x - 8, y, inner + 16, 30, {65, 47, 31, 230});
                ui.box(x - 8, y, 3, 30, amber);
            }
            ui.label(std::to_string(i + 1) + ".", x, y + 5, 15, active ? amber : i < cursor ? success : muted, 30);
            ui.label(app::active_action_label(agent->steps[i].kind, active ? agent->cargo_phase : sim::CargoPhase::None),
                  x + 32, y + 4, 16,
                  active ? amber : i < cursor ? muted : ink, inner - 32);
        }
    }
    ui.box(x, top + footer, inner, 1, rule);
    ui.label("Tab   Список агентов",
          x, top + footer + 12, 13, muted, inner);

    const float inset = right + pad;
    const std::size_t available = static_cast<std::size_t>(std::max(1.f, std::floor((height - top - 138) / 49)));
    const auto entries = agent ? std::min(available, agent->log.size()) : 0;
    agent_panel = panel(right, 116 + 49 * std::max<std::size_t>(1, entries));
    ui.label(agent ? "Бортовой журнал агента" : "Бортовой журнал", inset, top + 16, 19, ink, inner);
    ui.label("Время симуляции", inset, top + 57, 14, muted, inner);
    ui.label(clock_text(simulation_state.tick()), inset, top + 52, 18, ink, inner, 1);
    ui.box(inset, top + 91, inner, 1, rule);
    if (!entries) {
        const auto message = reserve ? "Доступен для рейса в F7" :
            pilot ? "Ручное управление" : !agent ? "Агент не назначен" :
            agent->history_enabled ? "Действий пока нет" : "Запись журнала отключена";
        ui.label(message, inset, top + 119, 15, muted, inner);
        return;
    }
    for (std::size_t i = 0; i < entries; ++i) {
        const auto& event = agent->log[agent->log.size() - i - 1];
        const float y = top + 106 + i * 49;
        const auto* system = simulation_state.map_system_for_beacon(event.target);
        std::string detail;
        if (!event.outcome && agent->weather_wait) detail = "Шторм · ожидание прохода";
        else if (!event.outcome && agent->weather_detour) detail = "Обход варп-шторма";
        else if (!event.outcome) detail = agent->cargo_phase == sim::CargoPhase::None ?
            "Выполняется" : app::active_action_label(event.kind, agent->cargo_phase);
        else if (*event.outcome == agents::ActionOutcome::Rejected) detail = "Отклонено";
        else if (*event.outcome == agents::ActionOutcome::Cancelled) detail = "Отменено";
        else detail = "Выполнено";
        if (system) detail += "  ·  " + system->name;
        const bool done = event.outcome == agents::ActionOutcome::Succeeded;
        ui.label(clock_text(event.tick), inset, y + 2, 14, muted, 78);
        ui.label(app::action_label(event.kind), inset + 84, y, 16, event.outcome ? ink : amber, inner - 84);
        ui.label(detail, inset + 84, y + 22, 13, done ? success : muted, inner - 84);
    }
}

void Application::draw_station_observer(const sim::OrbitalStationRead& station, float scale) {
    const ObserverCanvas ui{window, font, scale};
    const auto width = window.getSize().x / scale;
    const auto panel_width = std::min(324.f, width * .32f);
    constexpr float top = 74, left = 28, pad = 18, x = left + pad;
    const float inner = panel_width - 2 * pad;
    const float right = width - left - panel_width;
    const auto panel = [&](float start, float height) {
        ui.box(start, top, panel_width, height, surface);
        ui.box(start, top, panel_width, 2, success);
        return sf::FloatRect(start * scale, top * scale, panel_width * scale, height * scale);
    };
    const auto* controller = game.station_controller(station.id);
    const auto* system = simulation_state.map_system(station.current_system_id);
    const auto& depots = game.civilians().depots();
    const auto store = controller ? depots.find(controller->depot) : depots.end();
    const bool managed = controller && controller->mode != sim::StationControl::Passive;
    const auto range = game.terminal_range(station.id);
    const auto count = std::ranges::count_if(station.ports, [](const auto& port) { return port.occupied_ship.has_value(); });
    observer_panel = panel(left, 399);
    ui.label("Станция №" + std::to_string(station.id), x, top + 14, 21, ink, inner);
    ui.label(system ? system->name : station.name, x, top + 47, 16, success, inner);
    ui.box(x, top + 80, inner, 1, rule);
    const auto row = [&](int index, const std::string& title, const std::string& value, sf::Color color = ink) {
        const float y = top + 150 + 29 * index;
        ui.label(title, x, y, 15, muted, inner - 100);
        ui.label(value, x + inner - 100, y, 15, color, 100, 1);
    };
    ui.label(!managed ? "Пассивная станция" : controller->mode == sim::StationControl::Agent ?
        "Управляющий агент" : "Автоматический склад", x, top + 91, 14, muted, inner);
    const bool awaiting_delivery = store != depots.end() && store->second.reserved_in > 0;
    ui.label(!station.operational() ? "Не работает" : managed ? app::station_action(controller->decision, awaiting_delivery) :
        "Без самостоятельных заявок", x, top + 113, 17, amber, inner);
    if (store != depots.end()) {
        const auto& d = store->second;
        row(0, "Склад №" + std::to_string(store->first), std::to_string(d.stock) + " / " + std::to_string(d.capacity));
        row(1, "Норма склада", std::to_string(d.desired));
        row(2, "Ожидается", std::to_string(d.reserved_in), success);
        row(3, "К отгрузке", std::to_string(d.reserved_out));
        row(4, "Руда / лёд", std::to_string(d.minerals.ore) + " / " + std::to_string(d.minerals.ice));
    } else row(0, "Склад", "Нет");
    row(5, "Занято доков", std::to_string(count) + " / " + std::to_string(station.ports.size()));
    row(6, "Терминал", range > 0 ? fixed(range, 0) + " м" : "Нет", range > 0 ? success : muted);
    ui.box(x, top + 353, inner, 1, rule);
    ui.label("Tab   Корабли и станции", x, top + 366, 14, muted, inner);

    const auto entries = controller ? controller->history.size() : 0;
    agent_panel = panel(right, 109 + 45 * std::max<std::size_t>(1, entries));
    const auto inset = right + pad;
    ui.label("Журнал станции", inset, top + 15, 20, ink, inner);
    ui.label("Время симуляции", inset, top + 55, 14, muted, inner - 88);
    ui.label(clock_text(simulation_state.tick()), inset, top + 53, 16, ink, inner, 1);
    ui.box(inset, top + 90, inner, 1, rule);
    if (!entries) ui.label("Решений пока нет", inset, top + 109, 15, muted, inner);
    for (std::size_t i = 0; i < entries; ++i) {
        const auto& decision = controller->history[entries - i - 1];
        const float y = top + 109 + i * 45;
        ui.label(clock_text(decision.tick), inset, y, 14, muted, 75);
        ui.label(app::station_action(decision), inset + 79, y, 15, i ? ink : amber, inner - 79);
    }
}
