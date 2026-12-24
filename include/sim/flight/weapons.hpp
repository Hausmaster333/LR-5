#pragma once

#include "sim/physics/rigid_body.hpp"
#include "sim/physics/constants.hpp"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

enum class WeaponType {
    StandardMissile, // Неуправляемая ракета
    HomingMissile, // Самонаводящаяся ракета
    Railgun // Электромагнитное орудие (рельсотрог)
};

enum class MissileType {
    Standard, // Неуправляемая ракета
    Homing // Ракета с системой наведения
};

enum class GuidanceState {
    None,       // Наведение не предусмотрено.
    Tracking,   // Цель обнаружена и сопровождается.
    Lost,       // Захваченная цель потеряна.
    Ballistic   // Ракета продолжает неуправляемый полёт.
};

enum class TargetSelectionStatus {
    Acquired,
    Empty,
    OutOfRange
};

struct FireResult {
    bool success{false}; // Признак успешного выстрела.
    std::optional<std::uint32_t> missile_id;
    std::optional<std::uint32_t> projectile_id;
    std::string error;
};

struct TargetSelectionResult {
    TargetSelectionStatus status{TargetSelectionStatus::Empty};
    std::optional<std::uint32_t> target_id;
    double distance{0.0}; // м
};

struct GunTurret {
    Vec2 local_position{}; // Где крепится в координатах корпуса, м
    double local_angle{0.0}; // Текущий локальный угол, радианы
    double desired_local_angle{0.0}; // Требуемый угол упреждения, радианы
    double maximum_turn_rate{constants::pi / 2.0}; // Скорость наведения, рад/с
    double aim_error{0.0}; // Остаточная ошибка наведения, радианы
    double muzzle_flash_timer{0.0}; // Время отображения вспышки, с
    double reload_timer{0.0}; // Оставшееся время перезарядки, с
    bool has_firing_solution{false}; // Найдена ли точка встречи с целью
};

struct MissileSpecification {
    double wet_mass{250.0}; // Масса с топливом, кг
    double fuel_mass{130.0}; // Запас топлива, кг
    double maximum_thrust{20'000.0}; // Максимальная тяга, Н
    double specific_impulse{280.0}; // Удельный импульс двигателя, с
    double collision_radius{2.0}; // Радиус взрывателя, м
    double seeker_range{10000.0}; // Дальность сопровождения цели, м
    double turn_rate{constants::pi}; // Предельная скорость поворота, рад/с
    double lifetime{30.0}; // Максимальное время полёта, с
    bool heavy_sprite{false}; // Использовать ли спрайт тяжёлой ракеты

    double dry_mass() const { return wet_mass - fuel_mass; } // "Сухая" масса ракеты
    bool operator==(const MissileSpecification&) const = default;
};

struct RailgunSpecification {
    double projectile_mass{40.0}; // Масса одного снаряда, кг
    double muzzle_velocity{2500.0}; // Скорость относительно орудия, м/с
    double projectile_radius{1.0}; // Радиус хитбокса снаряда, м
    double projectile_lifetime{8.0}; // Время существования снаряда, с
    double reload_time{0.5}; // Время перезарядки, с
};

struct Missile {
    std::uint32_t id{0};
    std::uint32_t owner_ship_id{0};
    std::uint32_t current_system_id{0};
    MissileType type{MissileType::Standard}; // Тип ракеты
    RigidBody2D body;
    Vec2 previous_position{};
    double dry_mass{0.0}; // "Сухая" масса без топлива, кг
    double fuel_mass{0.0}; // Остаток топлива, кг
    double initial_fuel_mass{0.0}; // Начальный запас топлива, кг
    double maximum_thrust{0.0}; // Максимальная тяга, Н
    double specific_impulse{0.0}; // Удельный импульс, с
    double age{0.0}; // Время после пуска, с
    double collision_radius{2.0}; // Радиус хитбокса, м
    double seeker_range{10'000.0}; // Дальность сопровождения, м
    double turn_rate{constants::pi}; // Скорость поворота, рад/с
    double lifetime{30.0}; // Максимальное время полёта, с
    double actual_thrust{0.0}; // Текущая тяга двигателя, Н
    bool heavy_sprite{false};
    bool alive{true};
    std::optional<std::uint32_t> target; // ID цели
    GuidanceState guidance_state{GuidanceState::None}; // Состояние наведения

    double total_mass() const { return dry_mass + fuel_mass; }

    // Вычисляет расход топлива на полной тяге
    double mass_flow_at_full_thrust() const;

    // Проверяет нахождение цели в зоне сопровождения
    bool can_track(const Vec2& target_position) const { return (target_position - body.position).length() <= seeker_range; };
};

struct Projectile {
    std::uint32_t id{0};
    std::uint32_t owner_ship_id{0};
    std::uint32_t current_system_id{0};
    RigidBody2D body;
    Vec2 previous_position{};
    double radius{1.0}; // Радиус взрывателя, м
    double age{0.0}; // Время после выстрела, с
    double lifetime{8.0}; // Максимальное время существования, с
    bool alive{true};
};

} // namespace sim
