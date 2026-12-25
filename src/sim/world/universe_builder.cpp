#include "sim/world/universe_builder.hpp"

#include "sim/physics/constants.hpp"
#include "sim/world/orbital_motion.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace sim {
namespace {

using Key = std::uint32_t;
using Point = spatial::Point;

std::mt19937_64 stream(std::uint64_t seed, Key stage, Key galaxy, Key system) {
    std::seed_seq sequence{static_cast<Key>(seed), static_cast<Key>(seed >> 32), stage, galaxy, system};
    return std::mt19937_64(sequence);
}

double unit(std::mt19937_64& random) {
    return static_cast<double>(random() >> 11) * 0x1.0p-53;
}

Point sample(const SpatialDistribution& plan, std::mt19937_64& random) {
    const double u = unit(random);
    const double v = unit(random);
    const double radius = plan.radius_ly * std::sqrt(u);
    const double angle = 2 * constants::pi * v;
    switch (plan.shape) {
        case GalaxyShape::Square:
            return {plan.radius_ly * (2 * u - 1), plan.radius_ly * (2 * v - 1)};
        case GalaxyShape::Disk:
            return {radius * std::cos(angle), radius * std::sin(angle)};
        case GalaxyShape::Spiral: {
            const auto arm = random() % 3;
            const double phase = arm * 2 * constants::pi / 3 + 7 * std::sqrt(u) + (v - 0.5) * 0.4;
            return {radius * std::cos(phase), radius * std::sin(phase)};
        }
        case GalaxyShape::Clusters: {
            const double phase = (random() % 5) * 2 * constants::pi / 5;
            return {0.65 * plan.radius_ly * std::cos(phase) + 0.2 * radius * std::cos(angle),
                    0.65 * plan.radius_ly * std::sin(phase) + 0.2 * radius * std::sin(angle)};
        }
    }
    throw std::invalid_argument("unknown galaxy shape");
}

class SpacingGrid {
    private:
        using Cell = std::pair<std::int64_t, std::int64_t>;
        std::map<Cell, std::vector<Point>> cells;
        double spacing;

    public:
        explicit SpacingGrid(double interval) : spacing(interval) {}

        bool insert(Point point) {
            if (spacing == 0) return true;
            // Нижняя граница размера ячейки удерживает координату в пределах int64.
            const double width = std::max(spacing, 1.0e-5);
            const auto x = static_cast<std::int64_t>(std::floor(point.x / width));
            const auto y = static_cast<std::int64_t>(std::floor(point.y / width));
            for (auto i = x - 1; i <= x + 1; ++i) {
                for (auto j = y - 1; j <= y + 1; ++j) {
                    const auto found = cells.find({i, j});
                    if (found == cells.end()) continue;
                    for (auto other : found->second)
                        if (std::hypot(point.x - other.x, point.y - other.y) < spacing) return false;
                }
            }
            cells[{x, y}].push_back(point);
            return true;
        }
};

void validate_distribution(const SpatialDistribution& spec) {
    if (!(spec.radius_ly > 0 && spec.radius_ly <= 1e12)
        || !(spec.minimum_spacing_ly >= 0 && std::isfinite(spec.minimum_spacing_ly)))
        throw std::invalid_argument("invalid spatial distribution");
}

Point place(const SpatialDistribution& spec, SpacingGrid& grid, std::mt19937_64 random,
            const char* kind, Key key) {
    for (unsigned attempt = 0; attempt < 256; ++attempt) {
        const auto point = sample(spec, random);
        if (grid.insert(point)) return point;
    }
    throw std::runtime_error(std::string("spacing attempts exhausted for ") + kind + " " + std::to_string(key));
}

struct Site {
    Point point;
    std::string name;
    SystemSource source;
};

struct Region {
    const GalaxyPlan* plan;
    Point center;
    std::map<Key, Site> sites;
};

std::map<Key, Region> layout(const UniversePlan& plan) {
    std::map<Key, Region> regions;
    std::set<Key> owners;
    // Даже пустая звёздная система занимает два ID (система и звезда).
    std::uint64_t minimum_ids = plan.galaxies.size() + 2ULL * (plan.catalog.size() + plan.authored.size());
    validate_distribution(plan.centers);
    SpacingGrid centers(plan.centers.minimum_spacing_ly);
    for (const auto& galaxy : plan.galaxies) {
        minimum_ids += 2ULL * galaxy.additional_systems;
        if (minimum_ids >= std::numeric_limits<Key>::max()) throw std::overflow_error("world object IDs");
        validate_distribution(galaxy.systems);
        Point center;
        if (galaxy.center_ly) {
            center = {galaxy.center_ly->x, galaxy.center_ly->y};
            if (!spatial::valid(center) || !centers.insert(center))
                throw std::invalid_argument("invalid or conflicting galaxy center");
        }
        if (galaxy.name.empty() || !regions.emplace(galaxy.key, Region{&galaxy, center, {}}).second)
            throw std::invalid_argument("invalid or duplicate galaxy");
        if (galaxy.additional_systems && galaxy.additional_systems - 1 >
            std::numeric_limits<Key>::max() - galaxy.first_system_key)
            throw std::overflow_error("generated system key range");
    }

    const auto add_inputs = [&](const auto& records, SystemSource source) {
        for (const auto& record : records) {
            const auto [key, point] = record.location;
            auto region = regions.find(record.galaxy);
            if (region == regions.end() || record.name.empty() || !spatial::valid(point)
                || !owners.insert(key).second)
                throw std::invalid_argument("invalid or duplicate input system " + std::to_string(key));
            region->second.sites.emplace(key, Site{point, record.name, source});
        }
    };
    add_inputs(plan.catalog, SystemSource::Catalog);
    add_inputs(plan.authored, SystemSource::Authored);
    for (auto& [galaxy, region] : regions) {
        const auto& spec = *region.plan;
        if (!spec.center_ly)
            region.center = place(plan.centers, centers, stream(plan.seed, 0U, galaxy, 0U), "galaxy", galaxy);
        SpacingGrid grid(spec.systems.minimum_spacing_ly);
        for (const auto& [key, site] : region.sites) {
            if (!grid.insert(site.point))
                throw std::invalid_argument("spacing conflict at input system " + std::to_string(key));
        }
        for (Key i = 0; i < spec.additional_systems; ++i) {
            const Key key = spec.first_system_key + i;
            if (!owners.insert(key).second)
                throw std::invalid_argument("duplicate generated system " + std::to_string(key));
            const auto point = place(spec.systems, grid, stream(plan.seed, 1U, galaxy, key), "system", key);
            region.sites.emplace(key, Site{point, spec.name + "-" + std::to_string(key), SystemSource::Generated});
        }
        if (region.sites.empty()) throw std::invalid_argument("empty galaxy");
    }
    if (regions.empty()) throw std::invalid_argument("empty universe");
    for (const auto& [key, star] : plan.stars) {
        if (!owners.contains(key) || !(star.mass_kg > 0 && std::isfinite(star.mass_kg))
            || !(star.radius_m > 0 && std::isfinite(star.radius_m)))
            throw std::invalid_argument("invalid stellar parameters for system " + std::to_string(key));
    }
    return regions;
}

class ObjectIds {
    private:
        Key next{1};

    public:
        Key take() {
            if (next == std::numeric_limits<Key>::max()) throw std::overflow_error("world object IDs");
            return next++;
        }
};

void add_regions(StarSystem& system, const UniversePlan& plan, std::mt19937_64 random) {
    const auto& star = system.celestial_bodies.front();
    double outer_edge = std::max(10 * star.radius, constants::astronomical_unit);
    for (const auto& planet : system.celestial_bodies) {
        if (planet.type != CelestialBodyType::Planet) continue;
        const double axis = planet.orbit.semi_major_axis;
        const double eccentricity = planet.orbit.eccentricity;
        const double hill = axis * (1 - eccentricity) * std::cbrt(planet.mass / (3 * star.mass));
        outer_edge = std::max(outer_edge, axis * (1 + eccentricity) + hill);
        // Внешний край кольца остаётся внутри орбиты потенциального спутника.
        const double outer = std::min(2.4 * planet.radius, 0.1 * hill);
        const double inner = 1.3 * planet.radius;
        if (unit(random) < plan.ring_probability && outer > inner)
            system.orbital_regions.push_back({OrbitalRegionKind::PlanetaryRing, planet.id, inner, outer});
    }
    if (unit(random) < plan.belt_probability)
        system.orbital_regions.push_back({OrbitalRegionKind::AsteroidBelt, star.id, 1.2 * outer_edge, 1.6 * outer_edge});
}

void populate_system(StarSystem& system, ObjectIds& ids, std::mt19937_64 random,
                     std::mt19937_64 climate, const StellarParameters* custom) {
    const double scale = 0.6 + unit(random);
    CelestialBody star;
    star.id = ids.take();
    star.name = system.name + " A";
    star.type = CelestialBodyType::Star;
    star.mass = custom ? custom->mass_kg : 1.98847e30 * scale;
    star.radius = custom ? custom->radius_m : 6.957e8 * std::pow(scale, 0.8);
    const double volume = (4.0 / 3.0) * constants::pi * std::pow(star.radius, 3);
    if (!(volume > 0 && std::isfinite(volume) && star.mass / volume > 0 && std::isfinite(star.mass / volume)))
        throw std::invalid_argument("unrepresentable stellar density");
    system.celestial_bodies.push_back(star);

    const unsigned count = random() % 7;
    double axis = std::max(10 * star.radius, constants::astronomical_unit * (0.25 + 0.25 * unit(random)));
    for (unsigned i = 0; i < count; ++i) {
        CelestialBody planet;
        planet.id = ids.take();
        planet.name = system.name + " " + std::to_string(i + 1);
        planet.type = CelestialBodyType::Planet;
        planet.parent_body_id = star.id;
        planet.radius = 3e6 + 6e6 * unit(random);
        const double density = 3000 + 3000 * unit(random);
        planet.mass = (4.0 / 3.0) * constants::pi * std::pow(planet.radius, 3) * density;
        planet.orbit = {axis, 0.08 * unit(random), 2 * constants::pi * unit(random),
                        2 * constants::pi * unit(random), 0};
        const double periapsis = axis * (1 - planet.orbit.eccentricity);
        auto& env = planet.environment;
        env.temperature_k = 278 * std::pow(star.mass / 1.98847e30, .875) /
            std::sqrt(axis / constants::astronomical_unit);
        env.water = std::clamp(unit(climate) * 1.45 - .22, 0., 1.);
        env.clouds = unit(climate) * (density / 6000.);
        env.volcanism = std::clamp((env.temperature_k - 460.) / 175. + unit(climate) * .32, 0., 1.);
        if (env.temperature_k > 370.) env.water = 0;
        if (env.temperature_k < 210. && axis > 1.6 * constants::astronomical_unit && unit(climate) < .48) {
            const double radius = (2.1 + 4.9 * unit(climate)) * 1e7;
            const double mass = (4. / 3.) * constants::pi * std::pow(radius, 3) * (800 + unit(climate) * 800);
            const double hill = periapsis * std::cbrt(mass / (3 * star.mass));
            if (hill > 20 * radius && hill < .1 * periapsis && periapsis > star.radius + radius) {
                planet.radius = radius;
                planet.mass = mass;
                env.giant = true;
                env.clouds = 1;
                env.volcanism = 0;
            }
        }
        if (periapsis <= star.radius + planet.radius || planet.mass >= star.mass)
            throw std::invalid_argument("incompatible central star");
        system.celestial_bodies.push_back(planet);
        // Ограничиваем орбиту спутника долей радиуса сферы Хилла в перицентре.
        const double moon_axis = 0.2 * periapsis * std::cbrt(planet.mass / (3 * star.mass));
        if (random() % 3 == 0 && moon_axis > 4 * planet.radius) {
            CelestialBody moon;
            moon.id = ids.take();
            moon.type = CelestialBodyType::Satellite;
            moon.name = planet.name + " a";
            moon.parent_body_id = planet.id;
            moon.radius = planet.radius * 0.1;
            moon.mass = planet.mass * 0.001;
            moon.orbit = {moon_axis, 0, 0, 2 * constants::pi * unit(random), 0};
            system.celestial_bodies.push_back(moon);
        }
        axis *= 1.7 + 0.5 * unit(random);
    }
}

void initialize_orbits(StarSystem& system) {
    OrbitalMotionSystem{}.update(system, 0.0);
    for (auto& body : system.celestial_bodies) {
        if (!std::isfinite(body.body.position.length()) || !std::isfinite(body.body.velocity.length()))
            throw std::invalid_argument("nonfinite generated body state");
        body.previous_position = body.body.position;
    }
}

} // namespace

BuiltUniverse build_universe(const UniversePlan& plan) {
    if (!(plan.ring_probability >= 0 && plan.ring_probability <= 1 &&
          plan.belt_probability >= 0 && plan.belt_probability <= 1))
        throw std::invalid_argument("invalid orbital region probability");
    BuiltUniverse result;
    result.definition.defer_unobserved_orbits = true;
    ObjectIds ids;
    for (const auto& [key, region] : layout(plan)) {
        auto& galaxy = result.definition.universe.galaxies.emplace_back();
        galaxy.id = ids.take();
        galaxy.name = region.plan->name;
        galaxy.universe_position_ly = {region.center.x, region.center.y};
        for (const auto& [external, site] : region.sites) {
            auto& system = galaxy.star_systems.emplace_back();
            system.id = ids.take();
            system.name = site.name;
            system.interstellar_position_ly = {site.point.x, site.point.y};
            const auto star = plan.stars.find(external);
            const bool custom = star != plan.stars.end();
            // Параметры оболочки не расходуют случайные числа орбитального генератора.
            populate_system(system, ids, stream(plan.seed, 2U, key, external),
                            stream(plan.seed, 5U, key, external), custom ? &star->second : nullptr);
            if (plan.ring_probability > 0 || plan.belt_probability > 0)
                add_regions(system, plan, stream(plan.seed, 3U, key, external));
            initialize_orbits(system);
            result.origins.emplace(external, SystemOrigin{key, system.id, site.source, custom});
        }
    }
    return result;
}

} // namespace sim
