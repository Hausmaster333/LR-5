#pragma once

#include "sim/flight/spacecraft.hpp"
#include "sim/world/world_registry.hpp"

#include <memory>

namespace sim {

// Снимки мира и установки одной модели разделяют паспорт, состояние привода индивидуально.
template <class T>
struct ModuleSpecification {
    using SnapshotStorage = void;
    std::shared_ptr<const T> definition;
};

template <bool ReadOnly>
class SystemAddress {
    private:
        ObjectField<ReadOnly, Location>& location;
        WorldRegistry::Access<ReadOnly>& owner;

    public:
        SystemAddress(ObjectField<ReadOnly, Location>& address, WorldRegistry::Access<ReadOnly>& world)
            : location(address), owner(world) {}
        SystemAddress(const SystemAddress&) = default;

        operator std::uint32_t() const;
        SystemAddress& operator=(std::uint32_t system) requires (!ReadOnly);
        SystemAddress& operator=(const SystemAddress& other) requires (!ReadOnly) {
            return *this = static_cast<std::uint32_t>(other);
        }
};

template <bool ReadOnly>
class DockingAddress {
    private:
        struct Pointer {
            DockingReference reference;
            const DockingReference* operator->() const { return &reference; }
        };

        ObjectField<ReadOnly, Location>& location;
        WorldRegistry::Access<ReadOnly>& owner;

    public:
        DockingAddress(ObjectField<ReadOnly, Location>& address, WorldRegistry::Access<ReadOnly>& world)
            : location(address), owner(world) {}
        std::optional<DockingReference> value() const {
            return has_value() ? std::optional<DockingReference>{**this} : std::nullopt;
        }

        bool has_value() const { return std::holds_alternative<Docked>(location.value); }
        explicit operator bool() const { return has_value(); }
        DockingReference operator*() const;
        Pointer operator->() const { return {**this}; }
        bool operator==(const DockingReference& other) const { return has_value() && **this == other; }
        DockingAddress& operator=(const DockingReference& berth) requires (!ReadOnly);
        void reset() requires (!ReadOnly);
};

struct Attachment {
    using StableStorage = void;
    using SnapshotStorage = void;

    Vec2 local_position;
    double local_angle{};
};

struct AssemblyAttachment {
    using StableStorage = void;
    using SnapshotStorage = void;
    Vec2 position;
    double angle{};
};

struct Propulsion {
    using StableStorage = void;
    using SnapshotStorage = void;

    std::vector<ecs::Entity> engines;
    bool engine_work{};
    // Вектор тяги автоматики в мировых осях, в долях суммарной тяги двигателей.
    Vec2 assisted_throttle{};
};

template <class Description, template <bool> class View, bool ReadOnly>
class ModulesView {
    private:
        using Registry = WorldRegistry::Access<ReadOnly>;
        Registry& owner;
        const std::vector<ecs::Entity>& members;

    public:
        ModulesView(Registry& world, const std::vector<ecs::Entity>& modules) : owner(world), members(modules) {}

        class Iterator {
            private:
                Registry* owner{};
                std::vector<ecs::Entity>::const_iterator position;

            public:
                Iterator() = default;
                Iterator(Registry* world, std::vector<ecs::Entity>::const_iterator current)
                    : owner(world), position(current) {}
                using value_type = View<ReadOnly>;
                using reference = value_type;
                using difference_type = std::ptrdiff_t;
                using iterator_category = std::forward_iterator_tag;

                value_type operator*() const;
                Iterator& operator++() { ++position; return *this; }
                Iterator operator++(int) { const auto old = *this; ++*this; return old; }
                bool operator==(const Iterator&) const = default;
        };

        Iterator begin() const { return {&owner, members.begin()}; }
        Iterator end() const { return {&owner, members.end()}; }
        std::size_t size() const { return members.size(); }
        bool empty() const { return members.empty(); }
        View<ReadOnly> operator[](std::size_t index) const;
        View<ReadOnly> front() const { return (*this)[0]; }
        operator std::vector<Description>() const;
};

struct EngineSpecification {
    using SharedSpecification = void;

    std::string name;
    EngineRole role;
    double maximum_thrust;
    double specific_impulse;
    double maximum_gimbal;
    bool reverse_capable;
    double reverse_thrust_factor;
};

struct EngineThrust {
    using StableStorage = void;
    using SnapshotStorage = void;

    double gimbal_angle;
    bool active;
    double actual_thrust;
    bool reversing;
};

template <bool ReadOnly>
struct EngineView {
    const Vec2& local_position;
    const std::string& name;
    const EngineRole& role;
    const double& maximum_thrust;
    const double& specific_impulse;
    const double& maximum_gimbal;
    const bool& reverse_capable;
    const double& reverse_thrust_factor;
    ObjectField<ReadOnly, double>& gimbal_angle;
    ObjectField<ReadOnly, bool>& active;
    ObjectField<ReadOnly, double>& actual_thrust;
    ObjectField<ReadOnly, bool>& reversing;
    double mounting_angle{};

    operator Engine() const;
    static EngineView project(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity);
    double mass_flow_at_full_thrust() const;
};

struct TurretSpecification {
    using SharedSpecification = void;

    double maximum_turn_rate;
    double muzzle_offset{12.0};
};

struct TurretAim {
    using StableStorage = void;
    using SnapshotStorage = void;

    double local_angle;
    double desired_local_angle;
    double aim_error;
    bool has_firing_solution;
};

struct TurretCycle {
    using StableStorage = void;
    using SnapshotStorage = void;

    double muzzle_flash_timer;
    double reload_timer;
};

template <bool ReadOnly>
struct GunTurretView {
    const Vec2& local_position;
    const double& maximum_turn_rate;
    const double& muzzle_offset;
    ObjectField<ReadOnly, double>& local_angle;
    ObjectField<ReadOnly, double>& desired_local_angle;
    ObjectField<ReadOnly, double>& aim_error;
    ObjectField<ReadOnly, bool>& has_firing_solution;
    ObjectField<ReadOnly, double>& muzzle_flash_timer;
    ObjectField<ReadOnly, double>& reload_timer;

    operator GunTurret() const;
    static GunTurretView project(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity);
    void apply_aim(const GunTurret& value) requires (!ReadOnly);
};

} // namespace sim

#include "sim/flight/equipment.tpp"
