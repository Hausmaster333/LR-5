#pragma once

#include "sim/flight/spacecraft.hpp"
#include "sim/flight/station.hpp"
#include "sim/models/assembly.hpp"
#include "sim/world/asteroid.hpp"
#include "sim/world/universe.hpp"
#include "sim/world/circular_pair.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace sim {

// Готовые данные профиля без ссылки на работающую сессию.
struct InitialBeaconPlacement {
    std::uint32_t ship{};
    std::uint32_t beacon{};
};

struct InitialDockingPlacement {
    std::uint32_t ship{};
    std::uint32_t station{};
    std::size_t port{};
};

struct WorldDefinition {
    Universe universe;
    std::vector<Spacecraft> spacecraft;
    std::vector<OrbitalStation> stations;
    std::vector<Asteroid> asteroids;
    std::vector<InitialBeaconPlacement> beacon_placements;
    // Ноль зарезервирован для автономной сессии без пилота.
    std::uint32_t active_ship{};
    std::optional<CircularPairDefinition> circular_pair;
    std::vector<std::uint32_t> initial_orbit_stations;
    std::vector<std::uint32_t> initial_field_stations;
    std::vector<InitialDockingPlacement> initial_docking;
    // Контрольный профиль может не публиковать камни, сохранив поток RNG и номера после сборки.
    bool keep_starting_asteroids{true};
    std::shared_ptr<const PrototypeCatalog> catalog;
    std::vector<ModelPlacement> models;
    std::optional<std::uint32_t> observer_system;
    bool defer_unobserved_orbits{};
};

} // namespace sim
