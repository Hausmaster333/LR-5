#pragma once

#include "containers/disjoint_set.hpp"
#include "spatial/index.hpp"

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <istream>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace worldgen {

struct System {
    spatial::Item location;
    std::uint32_t galaxy{};
    std::string name;
    bool procedural{};
};

struct Connection {
    spatial::Id a, b;
    double distance_squared;
    bool backbone;
    bool enabled{true};
    bool a_to_b{true};
    bool b_to_a{true};
};

struct World {
    std::vector<System> systems;
    std::vector<Connection> connections;
    std::uint64_t seed{};
};

template <class Number>
Number field_number(std::string_view text) {
    Number value{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size()) throw std::invalid_argument("catalog number");
    return value;
}

// Формат версии 1: id,galaxy,x,y,name. Имена без запятой; координаты условны.
inline std::vector<System> load_catalog(std::istream& source) {
    std::string line;
    if (!std::getline(source, line)) throw std::invalid_argument("catalog header");
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line != "id,galaxy,x,y,name") throw std::invalid_argument("catalog header");
    std::vector<System> result;
    std::set<spatial::Id> seen;
    while (std::getline(source, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        if (result.size() == 2048) throw std::length_error("catalog capacity");
        std::string_view fields = line;
        const auto pop = [&] {
            const auto split = fields.find(',');
            if (split == std::string_view::npos) throw std::invalid_argument("catalog fields");
            const auto out = fields.substr(0, split);
            fields.remove_prefix(split + 1);
            return out;
        };
        const auto id = field_number<spatial::Id>(pop());
        const auto galaxy = field_number<std::uint32_t>(pop());
        const spatial::Point p{field_number<double>(pop()), field_number<double>(pop())};
        if (!spatial::valid(p) || fields.empty() || fields.find(',') != std::string_view::npos
            || !seen.insert(id).second) throw std::invalid_argument("catalog entry");
        result.push_back({{id, p}, galaxy, std::string(fields), false});
    }
    if (source.bad()) throw std::runtime_error("catalog read");
    return result;
}

struct GenerationConfig {
    std::uint64_t seed{};
    std::uint32_t galaxy{};
    std::size_t added_systems{};
    std::size_t extra_connections{};
    double maximum_range{};
};

inline World generate(std::vector<System> systems, GenerationConfig config) {
    if (systems.size() > 2048 || config.added_systems > 2048 - systems.size()
        || !(config.maximum_range >= 0 && config.maximum_range <= 2.0e12))
        throw std::invalid_argument("generation configuration");
    std::ranges::sort(systems, {}, [](const System& system) { return system.location.id; });
    for (std::size_t i = 0; i < systems.size(); ++i)
        if (!spatial::valid(systems[i].location.point)
            || (i && systems[i - 1].location.id == systems[i].location.id))
            throw std::invalid_argument("generation systems");
    std::mt19937_64 random(config.seed);
    for (std::size_t i = 0; i < config.added_systems; ++i) {
        if (!systems.empty() && systems.back().location.id == std::numeric_limits<spatial::Id>::max())
            throw std::overflow_error("system ID");
        const auto id = systems.empty() ? spatial::Id{0} : systems.back().location.id + 1;
        const auto coordinate = [&] { return static_cast<double>(random() % 20001) - 10000; };
        systems.push_back({{id, {coordinate(), coordinate()}}, config.galaxy,
            "system-" + std::to_string(id), true});
    }

    struct Candidate { std::size_t a, b; double distance; };
    std::vector<Candidate> candidates;
    const auto range_squared = config.maximum_range * config.maximum_range;
    std::map<std::uint32_t, std::vector<spatial::Item>> galaxies;
    std::map<spatial::Id, std::size_t> by_id;
    for (std::size_t i = 0; i < systems.size(); ++i) {
        galaxies[systems[i].galaxy].push_back(systems[i].location);
        by_id.emplace(systems[i].location.id, i);
    }
    for (auto& [galaxy, points] : galaxies) {
        const spatial::KdTree index(points);
        for (const auto p : points) {
            for (const auto q : index.query_radius(p.point, config.maximum_range)) {
                if (p.id < q.id) {
                    const auto distance = spatial::distance_squared(p.point, q.point);
                    if (distance <= range_squared) candidates.push_back({by_id.at(p.id), by_id.at(q.id), distance});
                }
            }
        }
    }
    std::ranges::sort(candidates, {}, [](Candidate c) { return std::tuple{c.distance, c.a, c.b}; });

    containers::DisjointSet parts(systems.size());
    std::vector<Connection> links;
    std::size_t extras{};
    // Крускал строит минимальный лес в разрешённой топологии, не нарушая дальность.
    for (const auto candidate : candidates) {
        const bool backbone = parts.unite(candidate.a, candidate.b);
        if (!backbone && extras == config.extra_connections) continue;
        if (!backbone) ++extras;
        links.push_back({systems[candidate.a].location.id, systems[candidate.b].location.id,
            candidate.distance, backbone});
    }
    return {std::move(systems), std::move(links), config.seed};
}

inline std::size_t components(const World& world) {
    containers::DisjointSet sets(world.systems.size());
    std::map<spatial::Id, std::size_t> indices;
    for (std::size_t i = 0; i < world.systems.size(); ++i)
        if (!indices.emplace(world.systems[i].location.id, i).second)
            throw std::invalid_argument("world repeated ID");
    for (const auto& link : world.connections)
        if (link.enabled && (link.a_to_b || link.b_to_a)) sets.unite(indices.at(link.a), indices.at(link.b));
    return sets.components();
}

} // namespace worldgen
