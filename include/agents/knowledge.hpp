#pragma once

#include <graph/types.hpp>

#include <cstdint>
#include <map>
#include <optional>

namespace agents {

enum class GateStatus {
    Open,
    Busy,
    Closed
};

enum class Freshness {
    Unknown,
    Stale,
    Current
};

enum class RouteUse {
    Excluded,
    Conditional,
    Available
};

struct GateObservation {
    GateStatus status;
    std::uint64_t revision;
    std::uint64_t observed_at;
};

struct KnownGate {
    Freshness freshness;
    std::optional<GateStatus> last_status;
};

class NavigationKnowledge {
    private:
        std::map<std::uint64_t, std::optional<GateObservation>> public_gates;

    public:
        void publish_edge(graph::EdgeId edge) {
            public_gates.try_emplace(edge.value);
        }

        bool observe(graph::EdgeId edge, GateObservation observation, std::uint64_t now) {
            const auto found = public_gates.find(edge.value);
            if (found == public_gates.end() || observation.observed_at > now) {
                return false;
            }
            auto& previous = found->second;
            // Поздняя доставка не должна откатывать версию источника.
            if (previous && (observation.revision < previous->revision ||
                (observation.revision == previous->revision &&
                 (observation.status != previous->status ||
                  observation.observed_at <= previous->observed_at)))) {
                return false;
            }
            previous = observation;
            return true;
        }

        KnownGate known(graph::EdgeId edge, std::uint64_t now, std::uint64_t lifetime) const {
            const auto found = public_gates.find(edge.value);
            if (found == public_gates.end() || !found->second || found->second->observed_at > now) {
                return {Freshness::Unknown, std::nullopt};
            }
            const auto& observation = *found->second;
            return {now - observation.observed_at <= lifetime ? Freshness::Current : Freshness::Stale,
                    observation.status};
        }

        RouteUse route_use(graph::EdgeId edge, std::uint64_t now,
                           std::uint64_t lifetime, bool safe_reserve) const {
            if (!public_gates.contains(edge.value)) {
                return RouteUse::Excluded;
            }
            const auto belief = known(edge, now, lifetime);
            if (belief.last_status == GateStatus::Closed) {
                return RouteUse::Excluded;
            }
            if (belief.freshness == Freshness::Current) {
                return RouteUse::Available;
            }
            return safe_reserve ? RouteUse::Conditional : RouteUse::Excluded;
        }
};

}
