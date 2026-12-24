#pragma once

#include "sim/physics/rigid_body.hpp"
#include "sim/flight/weapons.hpp"
#include "sim/flight/docking.hpp"
#include "sim/navigation/warp_drive.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

enum class SpacecraftClass {
    Interceptor, // Перехватчик
    MediumCruiser, // Крейсер
    HeavyBattleship, // Тяжёлый линкор
    Unclassified
};

enum class EngineRole {
    Main, // Основной двигатель / центральная группа
    Left, // Левая дополнительная группа
    Right // Правая дополнительная группа
};

struct LauncherDefinition {
    Vec2 exit_offset{};
    double reload_time{0.55};
};

struct ControlState {
    bool central_engine{false}; // Команда основной тяги W
    bool left_engine{false}; // Команда левой группы Q
    bool right_engine{false}; // Команда правой группы E
    bool retro_engine{false}; // Команда реверса S
    bool gimbal_left{false}; // Отклонение сопла клавишей A
    bool gimbal_right{false}; // Отклонение сопла клавишей D
};

struct Engine {
    std::string name;
    EngineRole role{EngineRole::Main}; // Класс двигателя
    Vec2 local_position{}; // Где крепится в координатах корпуса, м
    double maximum_thrust{0.0}; // Максимальная тяга, Н
    double specific_impulse{0.0}; // Удельный импульс двигателя, с
    double gimbal_angle{0.0}; // Текущее отклонение сопла, радианы
    double maximum_gimbal{0.0}; // Максимальное отклонение сопла, радианы
    bool active{false};
    double actual_thrust{0.0}; // Реальная тяга с учётом топлива, Н
    bool reverse_capable{true};
    bool reversing{false};
    double reverse_thrust_factor{0.30}; // Процент тяги при реверсе

    double mass_flow_at_full_thrust() const; // Вычисляет секундный расход топлива на полной тяге
};

} // namespace sim
