#pragma once

#include "sim/world/definition.hpp"
#include "worldgen/world.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace sim {

enum class GalaxyShape {
    Square,
    Disk,
    Spiral,
    Clusters
};

struct SpatialDistribution {
    GalaxyShape shape{GalaxyShape::Disk};
    double radius_ly{1000.0};
    double minimum_spacing_ly{};
};

struct GalaxyPlan {
    std::uint32_t key{};
    std::string name;
    std::optional<Vec2> center_ly;
    SpatialDistribution systems;
    std::uint32_t first_system_key{};
    std::uint32_t additional_systems{};
};

struct StellarParameters {
    double mass_kg{};
    double radius_m{};
};

struct UniversePlan {
    std::uint64_t seed{};
    SpatialDistribution centers{GalaxyShape::Disk, 1e8, 0};
    std::vector<GalaxyPlan> galaxies;
    std::vector<worldgen::System> catalog;
    std::vector<worldgen::System> authored;
    std::map<std::uint32_t, StellarParameters> stars;
    double ring_probability{0.25};
    double belt_probability{0.4};
};

enum class SystemSource {
    Catalog,
    Authored,
    Generated
};

struct SystemOrigin {
    std::uint32_t galaxy_key{};
    std::uint32_t system_id{};
    SystemSource source{};
    bool custom_star{};
};

struct BuiltUniverse {
    WorldDefinition definition;
    // Ключи источника независимы от внутренней нумерации объектов в Simulation.
    std::map<std::uint32_t, SystemOrigin> origins;
};

BuiltUniverse build_universe(const UniversePlan& plan);

} // namespace sim
