#pragma once

namespace sim {

template <class T>
auto PrototypeCatalog::Field<T>::store(T definition) -> Storage {
    if constexpr (shared) return std::make_shared<const T>(std::move(definition));
    else return definition;
}

template <class T>
const T* PrototypeCatalog::try_get(PrototypeId id) const {
    model(id);
    const auto* field = data.try_get<Field<T>>(id.key);
    if (!field) return nullptr;
    if constexpr (Field<T>::shared) return field->value.get();
    else return &field->value;
}

template <class... Ts>
std::vector<PrototypeId> PrototypeCatalog::matching() const {
    std::vector<PrototypeId> result;
    for (auto row : data.view<Published, Field<Ts>...>()) {
        result.push_back({identity_token, std::get<0>(row), std::get<1>(row).token});
    }
    return result;
}

template <class T, class... Args>
void PrototypeBuilder::emplace(Args&&... args) {
    using Field = PrototypeCatalog::Field<T>;
    auto& operations = record().operations;
    if (owner.data.has<Field>(key)) throw std::invalid_argument("duplicate definition");

    ModelOperation operation{
        typeid(T),
        [](ecs::Registry& data, ecs::Entity source, ecs::Entity target) {
            data.emplace<Field>(target, data.get<Field>(source));
        },
        [](ecs::Registry& data, ecs::Entity target) { data.remove<Field>(target); },
        nullptr
    };
    if constexpr (requires (WorldRegistry& world, ecs::Entity object, const typename Field::Storage& value) {
        instantiate(world, object, value);
    }) {
        operation.spawn = [](const ecs::Registry& data, ecs::Entity source, WorldRegistry& world, ecs::Entity object) {
            instantiate(world, object, data.get<Field>(source).value);
        };
    }

    operations.push_back(operation);
    try {
        owner.data.emplace<Field>(key, Field{Field::store(T{std::forward<Args>(args)...})});
    } catch (...) {
        operations.pop_back();
        throw;
    }
}

template <class T, class... Args>
void PrototypeBuilder::replace(Args&&... args) {
    record();
    auto* field = owner.data.try_get<PrototypeCatalog::Field<T>>(key);
    if (!field) throw std::invalid_argument("missing definition");
    field->value = PrototypeCatalog::Field<T>::store(T{std::forward<Args>(args)...});
}

template <class T>
void PrototypeBuilder::remove() {
    auto& operations = record().operations;
    if (!owner.data.remove<PrototypeCatalog::Field<T>>(key)) throw std::invalid_argument("missing definition");
    std::erase_if(operations, [](const auto& operation) { return operation.type == typeid(T); });
}

} // namespace sim
