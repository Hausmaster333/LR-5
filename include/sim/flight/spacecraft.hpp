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

struct LauncherMount {
    Vec2 position{};
    LauncherDefinition launcher{};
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

struct Spacecraft { // Состояния одного корабля
    std::uint32_t id{0}; // Уникальный ID корабля
    std::uint32_t current_system_id{0}; // ID системы, где находится корабль
    SpacecraftClass spacecraft_class{SpacecraftClass::Interceptor}; // Класс корабля
    std::string name;
    RigidBody2D body; // Физическое твёрдое тело
    Vec2 previous_position{}; // Прошлое положение
    double length{30.0}; // Длина корпуса, м
    double width{18.0}; // Ширина корпуса, м
    double dry_mass{28000.0}; // "Сухая" масса без топлива и БК, кг
    double fuel_mass{24000.0}; // Запас топлива, кг
    double maximum_fuel_mass{24000.0}; // Вместимость баков, кг
    std::uint64_t cargo_capacity_lots{};
    double warp_energy_j{1.0e9}; // Заряд отдельного накопителя варпа, Дж

    int standard_ammo{8};
    int homing_ammo{16};
    int railgun_ammo{0};

    double hit_points{100.0}; // Прочность
    double maximum_hit_points{100.0}; // Максимальная прочность
    double impact_energy_per_hit_point{3.0e6}; // Энергия на единицу урона, Дж
    double bounding_radius{15.0}; // Радиус широкого поиска контактов, м.
    std::vector<LauncherMount> launchers{{}};
    double weapon_cooldown{0.0}; // Задержка следующего пуска, с
    double radar_range{10000.0}; // Дальность РЛС, м
    double target_acquisition_range{6000.0}; // Дальность захвата цели, м
    int next_missile_hatch{0}; // Индекс следующей пусковой установки
    std::size_t next_turret{0}; // Индекс следующей турели
    std::vector<Engine> engines;
    std::vector<GunTurret> turrets;
    std::vector<CircleCollider> colliders; // Хитбоксы корпуса
    MissileSpecification standard_missile;
    MissileSpecification homing_missile;
    RailgunSpecification railgun;
    WeaponType selected_weapon{WeaponType::StandardMissile};
    std::optional<std::uint32_t> selected_target; // ID захваченной цели
    std::optional<DockingReference> docking; // Текущая станция и порт стыковки
    std::optional<DockingReference> docking_assist; // Цель мягкого захвата
    WarpDrive warp_drive;
    bool warp_capable{true};

    double total_mass() const;
    double moment_of_inertia() const;
    void update_mass_properties();

    // Возвращает мировую координату кормы корабля, нужно для проверки стыковки
    Vec2 stern_point() const { return body.position - rotated({length * 0.5, 0.0}, body.angle); }

    bool alive() const { return hit_points > 0.0; }
    bool physically_present() const noexcept { return alive() && warp_drive.state != WarpState::Transit; }
    bool physically_present_in(std::uint32_t system_id) const noexcept {
        return physically_present() && current_system_id == system_id;
    }
    bool docked() const { return docking.has_value(); }
};

} // namespace sim
