#pragma once

#include <factions/model.hpp>

#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <optional>
#include <queue>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace factions {

struct InfluenceEdge {
    std::size_t from{};
    std::size_t to{};
    double distance{};
    bool allowed{true};
};

struct InfluenceSource {
    FactionId faction{};
    std::size_t vertex{};
    double strength{};
};

struct InfluenceField {
    std::size_t vertex_count{};
    std::map<FactionId, std::vector<double>> by_faction;
};

inline InfluenceField compute_influence(std::size_t vertex_count, std::span<const InfluenceEdge> edges,
                                        std::span<const InfluenceSource> sources, double lambda) {
    if (!std::isfinite(lambda) || lambda < 0.0) {
        throw std::invalid_argument("Influence decay must be finite and nonnegative");
    }
    std::vector<std::vector<std::pair<std::size_t, long double>>> adjacency(vertex_count);
    for (const auto& edge : edges) {
        if (edge.from >= vertex_count || edge.to >= vertex_count) {
            throw std::out_of_range("Unknown influence edge vertex");
        }
        if (!std::isfinite(edge.distance) || edge.distance < 0.0) {
            throw std::invalid_argument("Influence edge distance must be finite and nonnegative");
        }
        if (edge.allowed) {
            adjacency[edge.from].emplace_back(edge.to, static_cast<long double>(lambda) * edge.distance);
        }
    }

    std::map<FactionId, std::vector<InfluenceSource>> grouped;
    for (const auto& source : sources) {
        if (source.vertex >= vertex_count) {
            throw std::out_of_range("Unknown influence source vertex");
        }
        if (!std::isfinite(source.strength) || source.strength < 0.0) {
            throw std::invalid_argument("Influence source strength must be finite and nonnegative");
        }
        grouped[source.faction].push_back(source);
    }

    InfluenceField result{vertex_count, {}};
    for (const auto& [faction, origins] : grouped) {
        // Максимизируем log(strength) - lambda * distance. Приращение
        // неположительно, поэтому один проход учитывает разные силы источников.
        const auto unreachable = -std::numeric_limits<long double>::infinity();
        std::vector<long double> scores(vertex_count, unreachable);
        std::priority_queue<std::pair<long double, std::size_t>> queue;
        for (const auto& source : origins) {
            if (source.strength == 0.0) {
                continue;
            }
            const auto score = std::log(static_cast<long double>(source.strength));
            if (score > scores[source.vertex]) {
                scores[source.vertex] = score;
                queue.emplace(score, source.vertex);
            }
        }
        while (!queue.empty()) {
            const auto [score, vertex] = queue.top();
            queue.pop();
            if (score != scores[vertex]) {
                continue;
            }
            for (const auto& [next, loss] : adjacency[vertex]) {
                const auto candidate = score - loss;
                if (candidate > scores[next]) {
                    scores[next] = candidate;
                    queue.emplace(candidate, next);
                }
            }
        }

        auto& row = result.by_faction[faction];
        row.reserve(vertex_count);
        for (const auto score : scores) {
            row.push_back(static_cast<double>(std::min(std::exp(score),
                static_cast<long double>(std::numeric_limits<double>::max()))));
        }
    }
    return result;
}

enum class InfluenceStatus {
    Neutral,
    Disputed,
    Dominant,
};

struct InfluenceThresholds {
    double neutral_below{0.01};
    double disputed_gap{0.05};
};

struct InfluenceClassification {
    InfluenceStatus status = InfluenceStatus::Neutral;
    std::optional<FactionId> leading;
    double strongest{};
    double runner_up{};
};

inline InfluenceClassification classify_influence(const InfluenceField& field, std::size_t vertex,
                                                   const InfluenceThresholds& thresholds = {}) {
    if (vertex >= field.vertex_count) {
        throw std::out_of_range("Unknown influence vertex");
    }
    if (!std::isfinite(thresholds.neutral_below) || thresholds.neutral_below < 0.0 ||
        !std::isfinite(thresholds.disputed_gap) || thresholds.disputed_gap < 0.0) {
        throw std::invalid_argument("Influence thresholds must be finite and nonnegative");
    }

    InfluenceClassification result;
    for (const auto& [faction, row] : field.by_faction) {
        const double value = row.at(vertex);
        if (value > result.strongest) {
            result.runner_up = result.strongest;
            result.strongest = value;
            result.leading = faction;
        } else if (value > result.runner_up) {
            result.runner_up = value;
        }
    }
    if (result.strongest == 0.0 || result.strongest < thresholds.neutral_below) {
        result.leading.reset();
    } else if (result.runner_up > 0.0 && result.strongest - result.runner_up <= thresholds.disputed_gap) {
        result.status = InfluenceStatus::Disputed;
        result.leading.reset();
    } else {
        result.status = InfluenceStatus::Dominant;
    }
    // Лидирующее влияние не задаёт владельца объекта или контролёра системы.
    return result;
}

} // namespace factions
