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
    if (weapon == sim::WeaponType::StandardMissile) return "STD MISSILE";
    if (weapon == sim::WeaponType::HomingMissile) return "HOMING";
    return "RAILGUN";
}

// Возвращает имя класса корабля
const char* Application::class_name(sim::SpacecraftClass type) {
    if (type == sim::SpacecraftClass::Interceptor) {
        return "INTERCEPTOR";
    }

    if (type == sim::SpacecraftClass::MediumCruiser) {
        return "MEDIUM CRUISER";
    }

    return "HEAVY BATTLESHIP";
}

// Возвращает состояние коррекции орбиты
const char* Application::stationkeeping_name(sim::StationkeepingState state) {
    if (state == sim::StationkeepingState::Off) {
        return "OFF";
    }

    if (state == sim::StationkeepingState::Correcting) {
        return "CORRECTING";
    }

    return "IDLE";
}

const char* Application::warp_state_name(sim::WarpState state) {
    if (state == sim::WarpState::Preparing) return "PREPARING";
    if (state == sim::WarpState::Opening) return "OPENING";
    if (state == sim::WarpState::Transit) return "TRANSIT";
    if (state == sim::WarpState::Exiting) return "EXITING";
    if (state == sim::WarpState::Cooldown) return "COOLDOWN";
    return "IDLE";
}

// Создает окно, симуляцию и ресурсы

namespace app {

const char* action_label(agents::ActionKind action) {
    switch (action) {
        case agents::ActionKind::Travel: return "Перелёт или подлёт";
        case agents::ActionKind::Dock: return "Очередь или стыковка";
        case agents::ActionKind::Refuel: return "Заправка";
        case agents::ActionKind::Repair: return "Ремонт";
        case agents::ActionKind::Undock: return "Отстыковка";
        case agents::ActionKind::Load: return "Приём груза";
        case agents::ActionKind::Deliver: return "Выдача груза";
        case agents::ActionKind::Arrive: return "Прибытие";
        case agents::ActionKind::Survey: return "Разведка";
        case agents::ActionKind::Approach: return "Подлёт к маяку";
    }
    return "Нет активного действия";
}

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
    return action_label(*record.action);
}

} // namespace app
