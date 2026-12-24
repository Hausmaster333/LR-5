#pragma once

#include "sim/physics/rigid_body.hpp"

#include <type_traits>

namespace sim {

struct Kinematics {
    using StableStorage = void;
    using SnapshotStorage = void;

    Vec2 position;
    Vec2 velocity;
    double angle{};
    double angular_velocity{};
};

struct RigidBody {
    using StableStorage = void;
    using SnapshotStorage = void;

    double mass{1.0};
    double inertia{1.0};
    Vec2 accumulated_force;
    double accumulated_torque{};
};

struct PreviousTransform {
    using StableStorage = void;
    using SnapshotStorage = void;

    Vec2 position;
    double angle{};
};

template <bool ReadOnly, class T>
using ObjectField = std::conditional_t<ReadOnly, const T, T>;

template <bool ReadOnly>
struct BodyView {
    ObjectField<ReadOnly, Vec2>& position;
    ObjectField<ReadOnly, Vec2>& velocity;
    ObjectField<ReadOnly, double>& angle;
    ObjectField<ReadOnly, double>& angular_velocity;
    ObjectField<ReadOnly, double>& mass;
    ObjectField<ReadOnly, double>& inertia;
    ObjectField<ReadOnly, Vec2>& accumulated_force;
    ObjectField<ReadOnly, double>& accumulated_torque;

    operator RigidBody2D() const;
    void clear_accumulators() requires (!ReadOnly);
    void apply_force(const Vec2& force) requires (!ReadOnly);
    void apply_force_at_point(const Vec2& force, const Vec2& world_point) requires (!ReadOnly);
    void apply_impulse_at_point(const Vec2& impulse, const Vec2& world_point) requires (!ReadOnly);
    void integrate_velocity_verlet(double time_step, const Vec2& gravity_before, const Vec2& gravity_after)
        requires (!ReadOnly);
};

} // namespace sim

#include "sim/physics/body_components.tpp"
