#pragma once

namespace sim {

template <class T>
PrototypeId publish_module(PrototypeCatalog& catalog, std::string name, MountKind kind, T definition,
    std::vector<Connection> required) {
    auto part = catalog.create(std::move(name));
    part.emplace<ModuleDefinition>(ModuleDefinition{kind, {}, std::move(required)});
    part.emplace<T>(std::move(definition));
    return catalog.publish(std::move(part));
}

} // namespace sim
