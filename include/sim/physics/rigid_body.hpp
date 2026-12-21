#pragma once

#include "sim/physics/vec2.hpp"

namespace sim {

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

} // namespace sim
