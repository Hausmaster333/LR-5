#pragma once

#include "sim/Physics.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace sim {

// Классы кораблей
enum class SpacecraftClass {
    Interceptor, // Перехватчик
    MediumCruiser, // Крейсер
    HeavyBattleship // Тяжёлый линкор
};

// Доступные кораблю системы вооружения
enum class WeaponType {
    StandardMissile, // Неуправляемая ракета
    HomingMissile, // Самонаводящаяся ракета
    Railgun // Электромагнитное орудие (рельсотрог)
};

// Два типа ракет
enum class MissileType {
    Standard, // Неуправляемая ракета
    Homing // Ракета с системой наведения
};

// Cпособ движения астероида
enum class AsteroidMotion {
    Static, // Движение по заранее заданной круговой орбите.
    Inertial, // Прямолинейное движение без гравитации.
    Gravitating // Свободное движение под действием гравитации.
};

// Описывает текущее состояние системы наведения ракеты.
enum class GuidanceState {
    None,       // Наведение не предусмотрено.
    Tracking,   // Цель обнаружена и сопровождается.
    Lost,       // Захваченная цель потеряна.
    Ballistic   // Ракета продолжает неуправляемый полёт.
};

// Результат после попытки выбрать цель
enum class TargetSelectionStatus {
    Acquired,
    Empty,
    OutOfRange
};

// Тип "группы" двигателя
enum class EngineRole {
    Main, // Основной двигатель / центральная группа
    Left, // Левая дополнительная группа
    Right // Правая дополнительная группа
};

// Класс стыковочного дока
enum class DockClass {
    Small,
    Medium,
    Heavy
};

enum class StationClass {
    SaturnComplex,
    TrappistResearch,
    AndromedaBastion
};

struct DockingReference {
    std::uint32_t station_id{0};
    std::size_t port_id{0};

    bool operator==(const DockingReference& other) const {
        return station_id == other.station_id && port_id == other.port_id;
    }

    bool operator!=(const DockingReference& other) const {
        return !(*this == other);
    }
};

// Показывает режим работы орбитальной коррекции станции
enum class StationkeepingState {
    Off, // Коррекция отключена пользователем
    Idle, // Ошибки находятся внутри мёртвой зоны
    Correcting // Двигатели исправляют орбиту станции
};

// Типы событий
enum class SimulationEventType {
    ShieldImpact, // Астероид коснулся силового щита
    StationImpact, // Астероид ударил конструкцию станции
    AsteroidDestroyed, // Астероид уничтожен
    SpacecraftDestroyed, // Корабль потерял все очки прочности
    CelestialImpact // Объект столкнулся с Сатурном или Паном
};

// Результат запуска ракеты или выстрела рельсотрона
struct FireResult {
    bool success{false}; // Признак успешного выстрела.
    std::optional<std::uint32_t> missile_id;
    std::optional<std::uint32_t> projectile_id;
    std::string error;
};

// Возвращает результат выбора астероида в качестве цели.
struct TargetSelectionResult {
    TargetSelectionStatus status{TargetSelectionStatus::Empty};
    std::optional<std::uint32_t> target_id;
    double distance{0.0}; // м
};

// Результат стыковки
struct DockingResult {
    bool success{false};
    bool docked{false};
    std::string error;
    bool assisting{false};
};

// Передаёт приложению одно кратковременное событие физического мира.
struct SimulationEvent {
    SimulationEventType type{SimulationEventType::ShieldImpact};
    std::uint32_t current_system_id{0};
    Vec2 position{}; // Место события, м
    Vec2 velocity{}; // Скорость источника, м/с
    std::uint32_t entity_id{0};
};

// Команды управления двигателем
struct ControlState {
    bool central_engine{false}; // Команда основной тяги W
    bool left_engine{false}; // Команда левой группы Q
    bool right_engine{false}; // Команда правой группы E
    bool retro_engine{false}; // Команда реверса S
    bool gimbal_left{false}; // Отклонение сопла клавишей A
    bool gimbal_right{false}; // Отклонение сопла клавишей D
};

// Описывает ближайший подходящий порт относительно выбранного корабля.
struct DockingSolution {
    bool has_port{false};
    std::uint32_t station_id{0};
    std::size_t port_id{0};
    double distance{0.0}; // Расстояние от кормы до порта, м
    double relative_speed{0.0}; // Относительная скорость порта, м/с
    double relative_angular_speed{0.0}; // Относительная угловая скорость, рад/с
    double orientation_error{0.0}; // Ошибка ориентации корпуса, рад
    bool can_dock{false};
};

// Диагностическая информация по кораблю
struct Telemetry {
    Vec2 net_force{}; // Суммарная сила с гравитацией, Н
    Vec2 acceleration{}; // Полное ускорение, м/с^2
    Vec2 saturn_acceleration{}; // Вклад гравитации Сатурна, м/с^2
    Vec2 pan_acceleration{}; // Вклад гравитации Пана, м/с^2
    double net_torque{0.0}; // Суммарный момент, Н*м
    double angular_acceleration{0.0}; // Угловое ускорение, рад/с^2
    double central_thrust{0.0}; // Тяга основной группы, Н
    double left_thrust{0.0}; // Тяга левой группы, Н
    double right_thrust{0.0}; // Тяга правой группы, Н
    double retro_thrust{0.0}; // Суммарная реверсивная тяга, Н
    double circular_speed{0.0}; // Локальная круговая скорость, м/с
    double circular_velocity_error{0.0}; // Отклонение от неё, м/с
};

// Диагностическая информация по станции
struct StationTelemetry {
    StationkeepingState stationkeeping_state{StationkeepingState::Idle}; // Режим коррекции
    Vec2 stationkeeping_force{}; // Сила орбитальной коррекции, Н
    double stationkeeping_mass_flow{0.0}; // Расход топлива коррекции, кг/с
    double attitude_control_torque{0.0}; // Момент стабилизации, Н·м
    double attitude_control_mass_flow{0.0}; // Расход топлива стабилизации, кг/с
    OrbitalElements orbit{};
};

} // namespace sim
