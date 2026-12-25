#pragma once

namespace sim {

template <bool ReadOnly>
SystemAddress<ReadOnly>::operator std::uint32_t() const {
    if (const auto* local = std::get_if<InSystem>(&location.value)) return local->system;
    if (const auto* transit = std::get_if<InTransit>(&location.value)) return transit->departure;
    if (const auto* docked = std::get_if<Docked>(&location.value)) {
        const auto* station = owner.template try_get<Location>(docked->station);
        if (station) return std::get<InSystem>(station->value).system;
    }
    return 0;
}

template <bool ReadOnly>
SystemAddress<ReadOnly>& SystemAddress<ReadOnly>::operator=(std::uint32_t system) requires (!ReadOnly) {
    location.value = InSystem{system};
    return *this;
}

template <bool ReadOnly>
DockingReference DockingAddress<ReadOnly>::operator*() const {
    const auto& berth = std::get<Docked>(location.value);
    return {owner.template get<Identity>(berth.station).id, berth.port};
}

template <bool ReadOnly>
DockingAddress<ReadOnly>& DockingAddress<ReadOnly>::operator=(const DockingReference& berth) requires (!ReadOnly) {
    const auto station = owner.resolve(berth.station_id);
    const auto* address = owner.template try_get<Location>(station);
    if (!address || !std::holds_alternative<InSystem>(address->value)) {
        throw std::invalid_argument("world: invalid docking station");
    }
    location.value = Docked{station, berth.port_id};
    return *this;
}

template <bool ReadOnly>
void DockingAddress<ReadOnly>::reset() requires (!ReadOnly) {
    const auto system = static_cast<std::uint32_t>(SystemAddress<ReadOnly>{location, owner});
    location.value = InSystem{system};
}

template <class Description, template <bool> class View, bool ReadOnly>
auto ModulesView<Description, View, ReadOnly>::Iterator::operator*() const -> value_type {
    return View<ReadOnly>::project(*owner, *position);
}

template <class Description, template <bool> class View, bool ReadOnly>
View<ReadOnly> ModulesView<Description, View, ReadOnly>::operator[](std::size_t index) const {
    return View<ReadOnly>::project(owner, members[index]);
}

template <class Description, template <bool> class View, bool ReadOnly>
ModulesView<Description, View, ReadOnly>::operator std::vector<Description>() const {
    std::vector<Description> result;
    result.reserve(size());
    for (const auto module : *this) result.push_back(static_cast<Description>(module));
    return result;
}

template <bool ReadOnly>
EngineView<ReadOnly>::operator Engine() const {
    return {
        name, role, local_position, maximum_thrust, specific_impulse, gimbal_angle, maximum_gimbal, active,
        actual_thrust, reverse_capable, reversing, reverse_thrust_factor
    };
}

template <bool ReadOnly>
EngineView<ReadOnly> EngineView<ReadOnly>::project(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    const auto& attachment = owner.template get<AssemblyAttachment>(entity);
    const auto& engine_specification = *owner.template get<ModuleSpecification<EngineSpecification>>(entity).definition;
    auto& engine_thrust = owner.template get<EngineThrust>(entity);
    return {attachment.position,
        engine_specification.name, engine_specification.role, engine_specification.maximum_thrust,
        engine_specification.specific_impulse, engine_specification.maximum_gimbal,
        engine_specification.reverse_capable, engine_specification.reverse_thrust_factor,
        engine_thrust.gimbal_angle, engine_thrust.active, engine_thrust.actual_thrust, engine_thrust.reversing,
        attachment.angle
    };
}

template <bool ReadOnly>
GunTurretView<ReadOnly>::operator GunTurret() const {
    return {
        local_position, local_angle, desired_local_angle, muzzle_offset, maximum_turn_rate, aim_error, muzzle_flash_timer,
        reload_timer, has_firing_solution
    };
}

template <bool ReadOnly>
GunTurretView<ReadOnly> GunTurretView<ReadOnly>::project(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity) {
    const auto& attachment = owner.template get<AssemblyAttachment>(entity);
    const auto& turret_specification = *owner.template get<ModuleSpecification<TurretSpecification>>(entity).definition;
    auto& turret_aim = owner.template get<TurretAim>(entity);
    auto& turret_cycle = owner.template get<TurretCycle>(entity);
    return {attachment.position,
        turret_specification.maximum_turn_rate, turret_specification.muzzle_offset,
        turret_aim.local_angle, turret_aim.desired_local_angle, turret_aim.aim_error,
        turret_aim.has_firing_solution,
        turret_cycle.muzzle_flash_timer, turret_cycle.reload_timer
    };
}

template <bool ReadOnly>
double EngineView<ReadOnly>::mass_flow_at_full_thrust() const {
    return specific_impulse <= 0.0 ? 0.0 : maximum_thrust / (specific_impulse * constants::standard_gravity);
}

template <bool ReadOnly>
void GunTurretView<ReadOnly>::apply_aim(const GunTurret& value) requires (!ReadOnly) {
    local_angle = value.local_angle;
    desired_local_angle = value.desired_local_angle;
    aim_error = value.aim_error;
    has_firing_solution = value.has_firing_solution;
}
} // namespace sim
