#pragma once

namespace sim {

template <class... Components>
auto WorldRegistry::view() & {
    return registry->view<Components...>();
}

template <class... Components>
auto WorldRegistry::view() const & {
    return std::as_const(*registry).view<Components...>();
}

template <class T, class... Args>
T& WorldRegistry::emplace(ecs::Entity entity, Args&&... args) {
    return registry->emplace<T>(entity, std::forward<Args>(args)...);
}

template <class T>
T& WorldRegistry::get(ecs::Entity entity) {
    return registry->get<T>(entity);
}

template <class T>
const T& WorldRegistry::get(ecs::Entity entity) const {
    return std::as_const(*registry).get<T>(entity);
}

template <class T>
T* WorldRegistry::try_get(ecs::Entity entity) noexcept {
    return registry->try_get<T>(entity);
}

template <class T>
const T* WorldRegistry::try_get(ecs::Entity entity) const noexcept {
    return std::as_const(*registry).try_get<T>(entity);
}

template <class T>
bool WorldRegistry::remove(ecs::Entity entity) {
    return registry->remove<T>(entity);
}

template <class T>
void WorldRegistry::remove_all() {
    std::vector<ecs::Entity> found;
    for (auto [entity, component] : std::as_const(*registry).view<T>()) found.push_back(entity);
    for (auto entity : found) registry->remove<T>(entity);
}

template <bool ReadOnly>
BodyView<ReadOnly> WorldRegistry::body(Access<ReadOnly>& owner, ecs::Entity entity) {
    auto& motion = owner.template get<Kinematics>(entity);
    auto& mass = owner.template get<RigidBody>(entity);
    return body<ReadOnly>(motion, mass);
}

template <bool ReadOnly>
BodyView<ReadOnly> WorldRegistry::body(ObjectField<ReadOnly, Kinematics>& motion,
    ObjectField<ReadOnly, RigidBody>& mass) {
    return {motion.position, motion.velocity, motion.angle, motion.angular_velocity, mass.mass,
        mass.inertia, mass.accumulated_force, mass.accumulated_torque};
}

template <class Description, template <bool> class View>
template <bool ReadOnly>
auto ObjectCollection<Description, View>::Iterator<ReadOnly>::operator*() const -> reference {
    if constexpr (ReadOnly) return (*position)->read;
    else return stable_write(**position);
}

template <class Description, template <bool> class View>
template <bool ReadOnly>
auto ObjectCollection<Description, View>::Iterator<ReadOnly>::operator->() const -> pointer {
    return &**this;
}

template <class Description, template <bool> class View>
template <bool ReadOnly>
auto ObjectCollection<Description, View>::Iterator<ReadOnly>::operator++() -> Iterator& {
    ++position;
    return *this;
}

template <class Description, template <bool> class View>
template <bool ReadOnly>
auto ObjectCollection<Description, View>::Iterator<ReadOnly>::operator++(int) -> Iterator {
    auto previous = *this;
    ++*this;
    return previous;
}

template <class Description, template <bool> class View>
const View<true>* ObjectCollection<Description, View>::find(ecs::Entity entity) const noexcept {
    const auto found = by_slot.find(entity.index);
    const auto* entry = found == by_slot.end() ? nullptr : found->second;
    return entry && entry->entity == entity ? &entry->read : nullptr;
}

template <class Description, template <bool> class View>
View<false>* ObjectCollection<Description, View>::find(ecs::Entity entity) {
    const auto found = by_slot.find(entity.index);
    auto* entry = found == by_slot.end() ? nullptr : found->second;
    return entry && entry->entity == entity ? &stable_write(*entry) : nullptr;
}

template <class Description, template <bool> class View>
std::optional<View<false>> ObjectCollection<Description, View>::write_view(ecs::Entity entity) {
    const auto found = by_slot.find(entity.index);
    if (found == by_slot.end() || found->second->entity != entity) return std::nullopt;
    const auto& entry = *found->second;
    auto result = project<false>(*entry.owner, entity);
    if constexpr (flight_projection) result.read_projection = &entry.read;
    return result;
}

template <class Description, template <bool> class View>
View<false>& ObjectCollection<Description, View>::stable_write(Entry& entry) {
    if constexpr (flight_projection) {
        if (!entry.write) {
            entry.write = std::make_unique<View<false>>(project<false>(*entry.owner, entry.entity));
            entry.write->read_projection = &entry.read;
        }
        return *entry.write;
    } else {
        return entry.write;
    }
}

template <class Description, template <bool> class View>
void ObjectCollection<Description, View>::index(WorldRegistry& owner, ecs::Entity entity) {
    const auto build_write = [&]() -> StoredWrite {
        if constexpr (flight_projection) return {};
        else return project<false>(owner, entity);
    };
    auto entry = std::make_unique<Entry>(Entry{entity, &owner, build_write(), project<true>(owner, entity)});
    const auto [position, inserted] = by_slot.emplace(entity.index, entry.get());
    if (!inserted) throw std::logic_error("world: object slot already indexed");
    try {
        order.push_back(std::move(entry));
    } catch (...) {
        by_slot.erase(position);
        throw;
    }
}

template <class Description, template <bool> class View>
void ObjectCollection<Description, View>::insert(WorldRegistry& owner, Description object) requires requires { object.id; } {
    const auto entity = owner.create(object.id);
    try {
        insert_registered(owner, entity, std::move(object));
    } catch (...) {
        owner.destroy(entity);
        throw;
    }
}

template <class Description, template <bool> class View>
void ObjectCollection<Description, View>::insert_registered(WorldRegistry& owner, ecs::Entity entity, Description object) requires requires { object.id; } {
    publish(owner, entity, std::move(object));
    index(owner, entity);
}

template <class Description, template <bool> class View>
void ObjectCollection<Description, View>::unindex(ecs::Entity entity) noexcept {
    by_slot.erase(entity.index);
    std::erase_if(order, [&](const auto& entry) { return entry->entity == entity; });
}

template <class Description, template <bool> class View>
void ObjectCollection<Description, View>::restore(WorldRegistry& owner, const ObjectCollection& source) {
    order.reserve(source.order.size());
    for (const auto& entry : source.order) index(owner, entry->entity);
}

template <class Description, template <bool> class View>
template <class Predicate>
void ObjectCollection<Description, View>::erase_if(WorldRegistry& owner, Predicate remove) {
    std::erase_if(order, [&](const auto& entry) {
        if (!remove(entry->read)) return false;
        owner.destroy(entry->entity);
        by_slot.erase(entry->entity.index);
        return true;
    });
}

} // namespace sim
