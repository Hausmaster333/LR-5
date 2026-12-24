#pragma once

#include "sim/flight/flight_objects.hpp"

namespace sim {

MassDefinition rectangular_mass(double mass, double length, double width);
MountPoint socket(std::string name, MountKind kind, Vec2 position = {}, std::vector<Connection> supplied = {});

template <class T>
PrototypeId publish_module(PrototypeCatalog& catalog, std::string name, MountKind kind, T definition,
    std::vector<Connection> required = {});

// Серии боеприпасов публикуются вместе с носителем. Пустая установка допустима.
PrototypeId publish_armed(PrototypeCatalog& catalog, PrototypeBuilder&& root, Ammunition ammo,
    std::optional<MissileSpecification> standard, std::optional<MissileSpecification> homing,
    std::optional<RailgunSpecification> railgun);

} // namespace sim

#include "sim/models/construction.tpp"
