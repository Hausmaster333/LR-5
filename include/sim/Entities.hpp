#pragma once

#include "sim/Physics.hpp"
#include "sim/SimulationTypes.hpp"
#include "sim/Warp.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sim {

// Двигатель корабля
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

// Турель с рельсотроном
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

// Характеристики одного класса ракет.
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
};

// Характеристики рельсотрона
struct RailgunSpecification {
    double projectile_mass{40.0}; // Масса одного снаряда, кг
    double muzzle_velocity{2500.0}; // Скорость относительно орудия, м/с
    double projectile_radius{1.0}; // Радиус хитбокса снаряда, м
    double projectile_lifetime{8.0}; // Время существования снаряда, с
    double reload_time{0.5}; // Время перезарядки, с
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
    double weapon_cooldown{0.0}; // Задержка следующего пуска, с
    double radar_range{10000.0}; // Дальность РЛС, м
    double target_acquisition_range{6000.0}; // Дальность захвата цели, м
    int next_missile_hatch{0}; // Счётчик чередования точек пуска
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

    double total_mass() const;
    double moment_of_inertia() const;

    // Возвращает мировую координату кормы корабля, нужно для проверки стыковки
    Vec2 stern_point() const { return body.position - rotated({length * 0.5, 0.0}, body.angle); }

    bool alive() const { return hit_points > 0.0; }
    bool physically_present() const noexcept { return alive() && warp_drive.state != WarpState::Transit; }
    bool physically_present_in(std::uint32_t system_id) const noexcept {
        return physically_present() && current_system_id == system_id;
    }
    bool docked() const { return docking.has_value(); }
    bool supports_weapon(WeaponType type) const { return type != WeaponType::Railgun || !turrets.empty(); }
};

// Хранит состояние отдельной запущенной ракеты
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

// Снаряд рельсотрона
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

struct Asteroid { // Состояние астероида
    std::uint32_t id{0};
    std::uint32_t current_system_id{0};
    AsteroidMotion motion{AsteroidMotion::Static}; // Закон движения
    RigidBody2D body;
    Vec2 previous_position{};
    std::uint32_t orbit_parent_body_id{0}; // Тело, относительно которого задана кинематическая орбита
    Vec2 orbital_anchor{}; // Начальный радиус-вектор орбиты
    double anchor_time{0.0}; // Время начала заданной орбиты, с
    double radius{10.0}; // Радиус, м
    double density{1000.0}; // Плотность, кг/м^3
    double last_ship_hit_time{-1000.0}; // Время последнего учтённого удара.
    std::uint32_t geometry_seed{0}; // Seed геометрии
    bool alive{true};
    bool shield_affected{false};
};

} // namespace sim
