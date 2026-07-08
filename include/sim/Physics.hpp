#pragma once

#include "sim/Vec2.hpp"

#include <cstddef>
#include <string>

namespace sim {

namespace constants {

constexpr double pi = 3.14159265358979323846;
constexpr double gravitational_constant = 6.67430e-11; // м^3/(кг*с^2)
constexpr double standard_gravity = 9.80665; // м/с^2
constexpr double fixed_time_step = 1.0 / 120.0; // с
constexpr double astronomical_unit = 149'597'870'700.0; // м
constexpr double light_year = 9.4607304725808e15; // м
constexpr double solar_mass = 1.9885e30; // кг
constexpr double solar_radius = 695.7e6; // м
constexpr double earth_mass = 5.97237e24; // кг
constexpr double earth_radius = 6.371e6; // м

constexpr double saturn_mass = 5.6834e26; // кг
constexpr double saturn_mean_radius = 58.232e6; // м
constexpr double pan_mass = 4.95e15; // кг
constexpr double pan_mean_radius = 14.1e3; // м
constexpr double pan_orbital_radius = 133.584e6; // м
constexpr double a_ring_inner_radius = 122.170e6; // м
constexpr double a_ring_outer_radius = 136.775e6; // м

constexpr double station_dry_mass = 12.0e9; // кг
constexpr double stationkeeping_fuel = 1.0e9; // кг
constexpr double station_width = 1400.0; // м
constexpr double station_height = 800.0; // м
constexpr double station_shield_radius = 1800.0; // м
constexpr double station_attitude_specific_impulse = 3000.0; // с
constexpr double station_max_angular_acceleration = 5.0e-6;  // рад/с^2

constexpr std::size_t target_asteroid_population = 60;
constexpr std::size_t maximum_asteroid_population = 80;

} // namespace constants

// Проверяет пересечение движущейся окружности с центром относительных координат
bool swept_relative_circle_hit(
    const Vec2& relative_start,
    const Vec2& relative_end,
    double combined_radius
);

// Плоское абсолютно твёрдое тело и накопленные внешние воздействия
struct RigidBody2D {
    Vec2 position{}; // Положение центра масс в мировых координатах, м
    Vec2 velocity{}; // Линейная скорость центра масс, м/с
    double angle{0.0}; // Угол корпуса относительно оси X, рад
    double angular_velocity{0.0}; // Угловая скорость, рад/с
    double mass{1.0}; // кг
    double inertia{1.0}; // Момент инерции относительно центра масс, кг*м^2
    Vec2 accumulated_force{}; // Сумма сил текущего шага, Н
    double accumulated_torque{0.0};  // Сумма моментов текущего шага, Н*м

    void clear_accumulators();

    void apply_force(const Vec2& force); // Добавляет силу
    void apply_force_at_point(const Vec2& force, const Vec2& world_point); // Добавляет силу и создаваемый ею момент относительно центра масс
    void apply_impulse_at_point(const Vec2& impulse, const Vec2& world_point); // Мгновенно изменяет линейную и угловую скорости заданным импульсом

    // Численный интегратор, переводит физическое тело из состояния в момент t в состояние t + dt
    void integrate_velocity_verlet(double time_step, const Vec2& gravity_before, const Vec2& gravity_after);
};

// Круговой хитбокс в координатах объекта
struct CircleCollider {
    Vec2 local_center{};
    double radius{0.0};
};

// Источник гравитации
struct GravitySource {
    std::string name;
    Vec2 position{}; // Положение центра, м
    Vec2 velocity{}; // Барицентрическая скорость, м/с
    Vec2 previous_position{};
    double mass{0.0}; // кг
    double radius{0.0}; // м
    bool enabled{true};
};

// Хранит рассчитанные элементы оскулирующей орбиты.
struct OrbitalElements {
    double semi_major_axis{0.0}; // Большая полуось, м
    double eccentricity{0.0}; // Эксцентриситет орбиты
    double periapsis{0.0}; // Радиус перицентра, м
    double apoapsis{0.0}; // Радиус апоцентра, м
    double specific_energy{0.0}; // Удельная орбитальная энергия, Дж/кг
    double phase_error_distance{0.0}; // Ошибка stationkeeping, м
};

} // namespace sim
