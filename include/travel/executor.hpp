#pragma once

#include "travel/planner.hpp"

#include <algorithm>
#include <cstdint>
#include <map>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace travel {

using ShipId = std::uint64_t;
using TransitId = std::uint64_t;

enum class State {
    Located,
    Queued,
    InTransit
};

enum class Outcome {
    Accepted,
    Waiting,
    Arrived,
    Replan,
    Ignored
};

struct Transit {
    TransitId id{};
    RouteLeg leg;
    Tick arrival{};
    std::uint32_t gate{};
};

struct Ship {
    graph::VertexId position;
    Resources resources;
    State state{State::Located};
    std::optional<Transit> transit;
};

class Executor {
    private:
        struct Request {
            ShipId ship;
            RouteLeg leg;
            Profile profile;
            std::uint32_t gate;
        };
        std::map<ShipId, Ship> ships;
        std::vector<Request> requests;
        TransitId serial{};

        bool occupied(std::uint32_t gate) const {
            return gate != 0 && std::ranges::any_of(ships, [&](const auto& entry) {
                return entry.second.transit && entry.second.transit->gate == gate;
            });
        }

        static std::optional<Quote> check(const Network& network, const RouteLeg& leg, const Profile& profile) {
            if (!network.contains_edge(leg.edge)) return std::nullopt;
            if (network.endpoints(leg.edge) != graph::Endpoints{leg.from, leg.to}) return std::nullopt;
            return TravelModel::estimate(network.edge(leg.edge), profile);
        }

    public:
        bool add_ship(ShipId id, graph::VertexId location, Resources resources) {
            if (!can_pay(resources, {})) return false;
            return ships.try_emplace(id, Ship{location, resources, State::Located, std::nullopt}).second;
        }

        const Ship& ship(ShipId id) const { return ships.at(id); }

        bool cancel(ShipId id) {
            auto& current = ships.at(id);
            if (current.state != State::Queued) return false;
            std::erase_if(requests, [=](const Request& r) { return r.ship == id; });
            current.state = State::Located;
            return true;
        }

        Outcome request(const Network& network, ShipId id, const RouteLeg& leg, const Profile& profile) {
            auto& current = ships.at(id);
            if (current.state != State::Located) return Outcome::Ignored;
            const auto quote = check(network, leg, profile);
            if (!quote || current.position != leg.from || !can_pay(current.resources, quote->metrics.use)) {
                return Outcome::Replan;
            }
            const auto& link = network.edge(leg.edge);
            const auto gate = link.passage == Passage::Gate ? link.gate_id : 0;
            requests.push_back({id, leg, profile, gate});
            current.state = State::Queued;
            return Outcome::Waiting;
        }

        // Вызывать после изменений доступности и обработки завершений данного тика.
        std::vector<std::pair<ShipId, Outcome>> admit(const Network& network, Tick now) {
            std::vector<std::pair<ShipId, Outcome>> result;
            result.reserve(requests.size());
            for (auto it = requests.begin(); it != requests.end();) {
                auto& current = ships.at(it->ship);
                const auto quote = check(network, it->leg, it->profile);
                const auto actual_gate = quote && network.edge(it->leg.edge).passage == Passage::Gate
                    ? network.edge(it->leg.edge).gate_id : 0;
                if (!quote || it->gate != actual_gate || !can_pay(current.resources, quote->metrics.use)
                    || quote->metrics.duration > std::numeric_limits<Tick>::max() - now
                    || serial == std::numeric_limits<TransitId>::max()) {
                    current.state = State::Located;
                    result.emplace_back(it->ship, Outcome::Replan);
                } else if (occupied(it->gate)) {
                    ++it;
                    continue;
                } else {
                    auto actual = it->leg;
                    actual.quote = *quote;
                    current.transit = Transit{++serial, actual, now + quote->metrics.duration, it->gate};
                    current.resources.fuel_kg -= quote->metrics.use.fuel_kg;
                    current.resources.energy_j -= quote->metrics.use.energy_j;
                    current.state = State::InTransit;
                    result.emplace_back(it->ship, Outcome::Accepted);
                }
                it = requests.erase(it);
            }
            return result;
        }

        Outcome arrive(ShipId id, TransitId transit, Tick now, bool exit_safe) {
            auto& current = ships.at(id);
            if (!current.transit || current.transit->id != transit || now < current.transit->arrival) {
                return Outcome::Ignored;
            }
            if (!exit_safe) return Outcome::Waiting;
            current.position = current.transit->leg.to;
            current.transit.reset();
            current.state = State::Located;
            return Outcome::Arrived;
        }
};

} // namespace travel
