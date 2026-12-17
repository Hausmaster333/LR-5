#pragma once

#include <algorithm>
#include <cmath>
#include <compare>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <utility>

namespace factions {

using FactionId = std::uint32_t;
using ObjectId = std::uint32_t;
using ShipId = std::uint32_t;

class Diplomacy {
    private:
        std::map<std::pair<FactionId, FactionId>, double> relations;
        std::set<std::pair<FactionId, FactionId>> alliances;

    public:
        void set_relationship(FactionId actor, FactionId controller, double value) {
            if (!std::isfinite(value) || value < -100.0 || value > 100.0) {
                throw std::invalid_argument("Faction relationship must be in [-100, 100]");
            }
            if (value == 0.0) {
                relations.erase({actor, controller});
            } else {
                relations.insert_or_assign({actor, controller}, value);
            }
        }

        double relationship(FactionId actor, FactionId controller) const {
            const auto entry = relations.find({actor, controller});
            return entry == relations.end() ? 0.0 : entry->second;
        }

        void set_allied(FactionId from, FactionId to, bool value) {
            if (value) {
                alliances.emplace(from, to);
            } else {
                alliances.erase({from, to});
            }
        }

        bool allied(FactionId from, FactionId to) const {
            return alliances.contains({from, to});
        }
};

enum class ObjectKind {
    Gate,
    Station,
    Edge,
};

struct AccessObject {
    ObjectKind kind = ObjectKind::Gate;
    ObjectId id{};
    auto operator<=>(const AccessObject&) const = default;
};

enum class AccessPolicy {
    PublicAccess,
    Allied,
    OwnerOnly,
    PermitRequired,
    Closed,
};

struct AccessRule {
    AccessPolicy policy = AccessPolicy::Closed;
    std::optional<FactionId> owner;
};

class Permits {
    private:
        std::map<std::pair<ShipId, AccessObject>, bool> decisions;

    public:
        void set(ShipId ship, AccessObject object, bool granted) {
            decisions.insert_or_assign({ship, object}, granted);
        }

        void clear(ShipId ship, AccessObject object) {
            decisions.erase({ship, object});
        }

        std::optional<bool> decision(ShipId ship, AccessObject object) const {
            const auto entry = decisions.find({ship, object});
            return entry == decisions.end() ? std::nullopt : std::optional{entry->second};
        }
};

inline bool allows(const AccessRule& rule, std::optional<FactionId> actor, ShipId ship,
                   AccessObject object, const Diplomacy& diplomacy, const Permits& permits) {
    const auto permit = permits.decision(ship, object);
    // Закрытие и адресный запрет имеют приоритет над любым разрешением.
    if (rule.policy == AccessPolicy::Closed || permit == false) {
        return false;
    }
    const bool own = actor && rule.owner && *actor == *rule.owner;
    switch (rule.policy) {
        case AccessPolicy::PublicAccess: return true;
        case AccessPolicy::Allied: return own || (actor && rule.owner && diplomacy.allied(*rule.owner, *actor));
        case AccessPolicy::OwnerOnly: return own;
        case AccessPolicy::PermitRequired: return permit == true;
        case AccessPolicy::Closed: return false;
    }
    return false;
}

struct HazardProfile {
    double natural{};
    double static_risk{};
    double hostility_scale{};
};

inline double hazard(const HazardProfile& profile, std::optional<FactionId> actor,
                     std::optional<FactionId> controller, const Diplomacy& diplomacy) {
    const auto valid = [](double value) { return std::isfinite(value) && value >= 0.0; };
    if (!valid(profile.natural) || !valid(profile.static_risk) || !valid(profile.hostility_scale)) {
        throw std::invalid_argument("Hazard profile values must be finite and nonnegative");
    }
    const double hostility = actor && controller
        ? std::max(0.0, -diplomacy.relationship(*actor, *controller)) / 100.0 : 0.0;
    const double total = profile.natural + profile.static_risk + hostility * profile.hostility_scale;
    return std::min(total, std::numeric_limits<double>::max());
}

} // namespace factions
