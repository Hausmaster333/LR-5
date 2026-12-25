#include "app/application.hpp"
#include "app/view_model.hpp"
#include <cmath>
#include <iomanip>
#include <sstream>

sf::String Application::utf8(const std::string& value) {
    return sf::String::fromUtf8(value.begin(), value.end());
}

// Форматирует число с заданной точностью
std::string Application::fixed(double value, int precision) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

// Добавляет инженерный префикс единицы
std::string Application::engineering(double value, const char* unit) {
    const double absolute = std::abs(value);
    if (absolute >= 1e9) return fixed(value / 1e9, 2) + " G" + unit;
    if (absolute >= 1e6) return fixed(value / 1e6, 2) + " M" + unit;
    if (absolute >= 1e3) return fixed(value / 1e3, 2) + " k" + unit;
    return fixed(value, 2) + " " + unit;
}

// Возвращает имя оружия для HUD
const char* Application::weapon_name(sim::WeaponType weapon) {
    if (weapon == sim::WeaponType::StandardMissile) return "Ракета";
    if (weapon == sim::WeaponType::HomingMissile) return "Самонаводящаяся ракета";
    return "Рельсотрон";
}

std::string Application::ship_label(const sim::SpacecraftRead& ship) const {
    const auto model = simulation_state.model_of(ship.id);
    const auto* info = model ? simulation_state.models().try_get<sim::Classification>(*model) : nullptr;
    auto label = ship.name.empty() ? std::string("Борт") : ship.name;
    label += " №" + std::to_string(ship.id);
    if (info && !info->name.empty() && info->name != ship.name) label += " · " + info->name;
    return label;
}

// Возвращает состояние коррекции орбиты
const char* Application::stationkeeping_name(sim::StationkeepingState state) {
    if (state == sim::StationkeepingState::Off) {
        return "выкл.";
    }

    if (state == sim::StationkeepingState::Correcting) {
        return "активна";
    }

    return "ожидание";
}

const char* Application::warp_state_name(sim::WarpState state) {
    if (state == sim::WarpState::Preparing) return "подготовка";
    if (state == sim::WarpState::Opening) return "открытие перехода";
    if (state == sim::WarpState::Transit) return "переход";
    if (state == sim::WarpState::Exiting) return "выход";
    if (state == sim::WarpState::Cooldown) return "охлаждение";
    return "ожидание";
}

// Создает окно, симуляцию и ресурсы

namespace app {

sf::String fold(sf::String name) {
    for (std::size_t i = 0; i < name.getSize(); ++i) {
        auto& code = name[i];
        if ((code >= 'A' && code <= 'Z') || (code >= 0x410 && code <= 0x42f)) code += 32;
        if (code == 0x401) code = 0x451;
    }
    return name;
}

std::string as_utf8(const sf::String& value) {
    const auto bytes = value.toUtf8();
    return {bytes.begin(), bytes.end()};
}

const char* decision_label(const sim::AgentActivity& agent) {
    if (agent.owner == agents::Controller::Player) return "Ручное управление";
    if (agent.collision) return agent.collision->maneuvering ? "P0 · Уклонение" : "P0 · Нет тяги";
    if (agent.weather_wait) return "Шторм · жду открытия пути";
    if (agent.weather_detour) return "Шторм · иду в обход";
    if (agent.maintenance || agent.mandatory) {
        if (agent.need == sim::CrewNeed::Repair) return agent.mandatory ? "P1 · Аварийный ремонт" : "Плановый ремонт";
        if (agent.need == sim::CrewNeed::Fuel) return agent.mandatory ? "P1 · Мало топлива" : "Дозаправка";
    }
    if (agent.idle) {
        if (agent.need == sim::CrewNeed::WarpEnergy) return "Нет энергии для варпа";
        switch (agent.policy) {
            case sim::WorkPolicy::Contracts: return "Поиск выгодной перевозки";
            case sim::WorkPolicy::Initiative: return "Проверка запасов станций";
            default: return "Ожидание заявки диспетчера";
        }
    }
    switch (agent.source) {
        case sim::WorkSource::Dispatcher: return "Назначено диспетчером";
        case sim::WorkSource::Contract: return "Выбран грузовой контракт";
        case sim::WorkSource::Shortage: return "Обнаружена нехватка груза";
        case sim::WorkSource::Order: return "Прямое поручение";
        case sim::WorkSource::Home: return "Возвращение на базу";
        case sim::WorkSource::Parking: return "Поиск свободной стоянки";
        case sim::WorkSource::Demand: return "Перебазирование к спросу";
        case sim::WorkSource::Exploration: return "Разведка сектора";
        default: return "На дежурстве";
    }
}

const char* role_name(agents::Role role) {
    switch (role) {
        case agents::Role::Idle: return "На дежурстве";
        case agents::Role::Cargo: return "Грузовой";
        case agents::Role::Scout: return "Разведывательный";
        case agents::Role::Service: return "Сервисный";
    }
    return "Без роли";
}

std::pair<std::string, std::string> transit_points(const sim::Simulation& world, const sim::WarpExecution& warp) {
    const sim::WorldSystem* from = nullptr;
    const sim::WorldSystem* to = nullptr;
    if (const auto& trip = warp.route.expedition) {
        from = world.map_system(trip->source);
        to = world.map_system(trip->destination);
    } else {
        const auto& ids = warp.route.beacon_ids;
        const auto i = warp.current_route_index;
        if (i < ids.size() && i + 1 < ids.size()) {
            from = world.map_system_for_beacon(ids[i]);
            to = world.map_system_for_beacon(ids[i + 1]);
            if (from && from == to) {
                const auto* a = world.map_beacon(ids[i]);
                const auto* b = world.map_beacon(ids[i + 1]);
                if (a && b) return {a->name, b->name};
            }
        }
    }
    return {from ? from->name : "Неизвестно", to ? to->name : "Неизвестно"};
}

std::string station_action(const sim::StationDecision& decision, bool awaiting_delivery) {
    if (decision.requested) return "Запрос · " + std::to_string(decision.requested) + " лот.";
    if (decision.mine) return decision.offer ? "Добыча и отгрузка" : "Заказ добычи";
    if (decision.offer) return "Предлагает груз";
    return awaiting_delivery ? "Ожидает поставку" : "Нет новых заявок";
}

const char* action_label(agents::ActionKind action) {
    switch (action) {
        case agents::ActionKind::Travel: return "Перелёт";
        case agents::ActionKind::Dock: return "Стыковка";
        case agents::ActionKind::Refuel: return "Заправка";
        case agents::ActionKind::Repair: return "Ремонт";
        case agents::ActionKind::Undock: return "Отстыковка";
        case agents::ActionKind::Load: return "Приём груза";
        case agents::ActionKind::Deliver: return "Разгрузка";
        case agents::ActionKind::Arrive: return "Прибытие";
        case agents::ActionKind::Survey: return "Разведка";
        case agents::ActionKind::RequestSupply: return "Заявка на снабжение";
        case agents::ActionKind::CommissionMining: return "Заказ добычи";
        case agents::ActionKind::OfferCargo: return "Предложение груза";
        case agents::ActionKind::Approach: return "Подлёт к маяку";
    }
    return "Нет активного действия";
}

const char* active_action_label(agents::ActionKind action, sim::CargoPhase phase) {
    switch (phase) {
        case sim::CargoPhase::Approach: return "Сближение со станцией";
        case sim::CargoPhase::WaitingForPort: return "Ожидание дока";
        case sim::CargoPhase::Docking: return "Заход в док";
        case sim::CargoPhase::Docked: return action == agents::ActionKind::Load ? "Погрузка в доке" : "Разгрузка в доке";
        case sim::CargoPhase::Mining: return "Добыча сырья";
        case sim::CargoPhase::Remote: return "Связь с терминалом";
        case sim::CargoPhase::None: return action_label(action);
    }
    return action_label(action);
}

std::string observed_action(const sim::CivilianInspection& record) {
    switch (record.refusal) {
        case sim::WarpIssue::Storm: return "Варп-шторм";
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
    return action_label(*record.action);
}

} // namespace app
