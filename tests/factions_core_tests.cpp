#include <factions/influence.hpp>
#include <factions/model.hpp>

#include <algorithm>
#include <array>
#include <vector>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

void require(bool condition) {
    if (!condition) {
        throw std::runtime_error("Faction core expectation failed");
    }
}

void diplomacy_and_access() {
    using namespace factions;
    Diplomacy diplomacy;
    Permits permits;
    const AccessObject gate{ObjectKind::Gate, 7};
    const AccessObject station{ObjectKind::Station, 7};
    diplomacy.set_relationship(2, 1, -60.0);
    diplomacy.set_relationship(1, 2, 90.0);
    require(!allows({AccessPolicy::Allied, 1}, 2, 10, gate, diplomacy, permits));
    diplomacy.set_allied(1, 2, true);
    require(allows({AccessPolicy::Allied, 1}, 2, 10, gate, diplomacy, permits));
    require(!allows({AccessPolicy::Allied, 2}, 1, 10, gate, diplomacy, permits));
    require(allows({AccessPolicy::OwnerOnly, 1}, 1, 10, gate, diplomacy, permits));
    require(!allows({AccessPolicy::OwnerOnly, 1}, 2, 10, gate, diplomacy, permits));
    permits.set(10, gate, true);
    require(allows({AccessPolicy::PermitRequired, 1}, {}, 10, gate, diplomacy, permits));
    require(!allows({AccessPolicy::PermitRequired, 1}, {}, 10, station, diplomacy, permits));
    require(!allows({AccessPolicy::Closed, 1}, 1, 10, gate, diplomacy, permits));
    permits.set(10, gate, false);
    require(!allows({AccessPolicy::PublicAccess, 1}, 1, 10, gate, diplomacy, permits));
    permits.clear(10, gate);
    require(allows({AccessPolicy::PublicAccess, 1}, {}, 10, gate, diplomacy, permits));
    require(hazard({1, 2, 10}, 2, 1, diplomacy) == 9.0);
    require(hazard({1, 2, 10}, 1, 2, diplomacy) == 3.0);
    require(hazard({1, 2, 10}, {}, 1, diplomacy) == 3.0);
    try {
        diplomacy.set_relationship(2, 1, std::numeric_limits<double>::quiet_NaN());
        require(false);
    } catch (const std::invalid_argument&) {
        require(diplomacy.relationship(2, 1) == -60.0);
    }
}

void directed_influence() {
    using namespace factions;
    const std::array edges{
        InfluenceEdge{0, 2, 5}, InfluenceEdge{1, 2, 1},
        InfluenceEdge{0, 2, 2}, InfluenceEdge{2, 3, 0, false},
        InfluenceEdge{2, 2, 0},
    };
    const std::array sources{InfluenceSource{1, 0, 8}, InfluenceSource{1, 1, 1},
                             InfluenceSource{2, 2, 1.05}, InfluenceSource{3, 3, 0}};
    const auto field = compute_influence(4, edges, sources, 1.0);
    require(std::abs(field.by_faction.at(1).at(2) - 8.0 * std::exp(-2.0)) < 1e-12);
    require(field.by_faction.at(2).at(0) == 0.0);
    require(field.by_faction.at(1).at(3) == 0.0);
    require(classify_influence(field, 3).status == InfluenceStatus::Neutral);
    require(classify_influence(field, 2).status == InfluenceStatus::Disputed);
    require(classify_influence(field, 0).leading == 1);
    require(classify_influence(compute_influence(4, edges, sources, 0.0), 2).leading == 1);
}

void influence_against_all_pairs() {
    using namespace factions;
    constexpr std::size_t n = 6;
    const auto infinity = std::numeric_limits<double>::infinity();
    const std::array sources{InfluenceSource{1, 0, 0.6}, InfluenceSource{1, 3, 0.9},
                             InfluenceSource{2, 4, 0.8}};
    for (unsigned fixture = 0; fixture < 24; ++fixture) {
        std::array<std::array<double, n>, n> shortest{};
        for (std::size_t i = 0; i < n; ++i) {
            shortest[i].fill(infinity);
            shortest[i][i] = 0;
        }
        std::vector<InfluenceEdge> edges;
        for (std::size_t a = 0; a < n; ++a) {
            for (std::size_t b = 0; b < n; ++b) {
                const auto mix = a * 113 + b * 79 + fixture * (7 + a * 3);
                const auto cost = static_cast<double>(mix % 11);
                const bool open = mix % 5 < 2;
                edges.push_back({a, b, cost, open});
                if (open) shortest[a][b] = std::min(shortest[a][b], cost);
            }
        }
        for (std::size_t via = 0; via < n; ++via)
            for (std::size_t a = 0; a < n; ++a)
                for (std::size_t b = 0; b < n; ++b)
                    shortest[a][b] = std::min(shortest[a][b], shortest[a][via] + shortest[via][b]);
        for (double decay : {0.0, 0.2}) {
            const auto field = compute_influence(n, edges, sources, decay);
            for (const auto& [faction, values] : field.by_faction) {
                for (std::size_t point = 0; point < n; ++point) {
                    double expected{};
                    for (const auto& source : sources)
                        if (source.faction == faction && std::isfinite(shortest[source.vertex][point]))
                            expected = std::max(expected, source.strength *
                                std::exp(-decay * shortest[source.vertex][point]));
                    require(std::abs(values.at(point) - expected) < 1e-12);
                }
            }
        }
    }
}

} // namespace

int main() {
    diplomacy_and_access();
    directed_influence();
    influence_against_all_pairs();
}
