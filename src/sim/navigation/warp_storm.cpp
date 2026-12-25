#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace sim {

namespace {

constexpr auto second = travel::ticks_per_second;

bool same_corridor(const RouteEdge& a, const RouteEdge& b) {
    if (a.id == b.id) return true;
    return a.from_node_id == b.to_node_id && a.to_node_id == b.from_node_id &&
           a.departure_gate_id == b.arrival_gate_id && a.arrival_gate_id == b.departure_gate_id;
}

} // namespace

Vec2 WarpStorm::center(travel::Tick time) const {
    return origin + velocity * (double(std::clamp(time, start, end()) - start) / second);
}

double WarpStorm::intensity(travel::Tick time) const {
    if (time < start || time >= end()) return 0;
    const auto phase = double(time - start) / duration;
    return peak * std::min({1.0, predictable ? 5 * phase : 1.0, 5 * (1 - phase)});
}

double WarpStorm::exposure(Vec2 from, Vec2 to, travel::Tick time) const {
    const auto offset = center(time) - from;
    const auto leg = to - from;
    const auto length2 = leg.length_squared();
    const auto t = length2 > 0 ? std::clamp(dot(offset, leg) / length2, 0.0, 1.0) : 0.0;
    const auto distance = (offset - t * leg).length();
    // В центральной трети интенсивность одинакова, на внешней границе она равна нулю.
    return intensity(time) * std::clamp(1.5 * (1 - distance / radius), 0.0, 1.0);
}

bool storm_blocks(double strength, double protection) {
    return strength >= 0.98 || strength >= 0.8 + 0.18 * protection;
}

std::uint32_t Simulation::add_storm(const WarpStorm& storm) {
    if (!(storm.peak > 0 && storm.peak <= 1) || storm.duration < second ||
        storm.start > std::numeric_limits<SimTick>::max() - storm.duration || storm.end() <= tick())
        throw std::invalid_argument("invalid storm intensity or lifetime");
    if (storm.corridor) {
        const auto* edge = route_graph().find_edge(*storm.corridor);
        if (!edge || edge->type != RouteEdgeType::Intergalactic)
            throw std::invalid_argument("unknown intergalactic corridor");
    } else if (!(storm.radius > 0 && std::isfinite(storm.radius)) ||
               !std::isfinite(storm.origin.length()) || !std::isfinite(storm.center(storm.end()).length()) ||
               !std::ranges::any_of(atlas(), [&](const auto& g) { return g.id == storm.galaxy; })) {
        throw std::invalid_argument("invalid galactic storm");
    }
    auto& world = world_entities();
    WorldRegistry::Insertion transaction(world);
    const auto id = next_id();
    world.emplace<WarpStorm>(world.create(id), storm);
    storm_ids.push_back(id);
    transaction.commit();
    return id;
}

const WarpStorm* Simulation::storm_by_id(std::uint32_t id) const {
    return world_entities().try_get<WarpStorm>(world_entities().resolve(id));
}

bool Simulation::remove_storm(std::uint32_t id) {
    if (!std::erase(storm_ids, id)) return false;
    world_entities().destroy(id);
    return true;
}

void Simulation::automatic_storms(bool enabled) {
    if (!enabled) next_storm.reset();
    else if (!next_storm) next_storm = tick() + 30 * second;
}

void Simulation::update_storms() {
    std::erase_if(storm_ids, [&](auto id) {
        if (storm_by_id(id)->end() > tick()) return false;
        world_entities().destroy(id);
        return true;
    });
    if (!next_storm || *next_storm > tick()) return;
    // Отдельная последовательность не сдвигает генератор астероидов и исходы рейсов.
    std::seed_seq key{seed_value, storm_cycle++, 0x57415250u};
    std::mt19937 random(key);
    WarpStorm storm;
    storm.predictable = random() % 5 != 0;
    storm.start = tick() + (storm.predictable ? 15 : 0) * second;
    storm.duration = (65 + random() % 41) * second;
    next_storm = storm.end() + (25 + random() % 46) * second;
    if (storm_cycle % 2 == 0) {
        std::uint32_t count = 0;
        for (const auto& edge : route_graph().edges()) {
            if (edge.type == RouteEdgeType::Intergalactic && random() % ++count == 0) storm.corridor = edge.id;
        }
    }
    if (!storm.corridor) {
        const WorldSystem* anchor = nullptr;
        std::uint32_t count = 0;
        for (const auto& galaxy : atlas()) {
            for (const auto& system : galaxy.star_systems) {
                if (system.navigation_beacons.empty() || random() % ++count) continue;
                anchor = &system;
                storm.galaxy = galaxy.id;
            }
        }
        if (!anchor) return;
        storm.radius = 12 + random() % 13;
        const auto drift = rotated({storm.radius * .7, 0}, std::ldexp(double(random()), -32) * 2 * constants::pi);
        storm.origin = anchor->interstellar_position_ly - drift;
        storm.velocity = drift * (2.0 * second / storm.duration);
    }
    add_storm(storm);
}

WarpWeather Simulation::regional_weather(std::uint32_t from, std::uint32_t to, std::uint32_t ship) const {
    if (from == to || storm_ids.empty()) return {};
    return assess_weather(nullptr, from, to, ship);
}

WarpWeather Simulation::warp_weather(const RouteEdge& edge, std::uint32_t ship) const {
    if (storm_ids.empty() && edge.conditions.storm == 0) return {};
    if (edge.type != RouteEdgeType::Intergalactic && !storm_ids.empty()) {
        const auto* a = route_graph().find_node(edge.from_node_id);
        const auto* b = route_graph().find_node(edge.to_node_id);
        const auto* source = a ? map_system_for_beacon(a->beacon_id) : nullptr;
        const auto* target = b ? map_system_for_beacon(b->beacon_id) : nullptr;
        if (source && target && source != target) return assess_weather(&edge, source->id, target->id, ship);
    }
    return assess_weather(&edge, 0, 0, ship);
}

WarpWeather Simulation::assess_weather(const RouteEdge* edge, std::uint32_t from, std::uint32_t to,
                                       std::uint32_t ship) const {
    if (from == to && (!edge || edge->type != RouteEdgeType::Intergalactic) &&
        (!edge || edge->conditions.storm == 0)) return {};
    const auto* vessel = ship ? find_spacecraft(ship) : nullptr;
    const double protection = vessel ? vessel->warp_drive.settings.storm_protection : 0;
    WarpWeather result;
    result.strength = edge ? edge->conditions.storm : 0;
    result.blocked = storm_blocks(result.strength, protection);
    const auto* galaxy = from != to ? map_galaxy_for_system(from) : nullptr;
    for (auto id : storm_ids) {
        const auto& storm = *storm_by_id(id);
        if (storm.corridor) {
            const auto* reference = route_graph().find_edge(*storm.corridor);
            if (!edge || !reference || !same_corridor(*reference, *edge)) continue;
        } else if (!galaxy || galaxy->id != storm.galaxy || map_galaxy_for_system(to) != galaxy) continue;
        const auto sample = [&](SimTick time) {
            return storm.corridor ? storm.intensity(time) :
                storm.exposure(map_system(from)->interstellar_position_ly, map_system(to)->interstellar_position_ly, time);
        };
        const auto strength = sample(tick());
        result.strength = std::max(result.strength, strength);
        const auto crest = storm.start + storm.duration / 5;
        if (storm.predictable && tick() < crest && sample(crest) > 0) result.warning = true;
        // На спаде сохраняем блокировку до снижения на 10 п.п., если плато закрыло путь.
        const auto fade = storm.end() - storm.duration / 5;
        if (storm_blocks(strength, protection) || (tick() > fade && storm_blocks(strength + .1, protection)
            && storm_blocks(sample(fade), protection))) {
            result.blocked = true;
            auto opens = storm.end();
            if (storm.corridor || storm.velocity.length_squared() == 0) {
                const auto threshold = std::min(.98, .8 + .18 * protection) - .1;
                const auto span = double(storm.duration) * threshold / (5 * sample(fade));
                opens -= static_cast<SimTick>(std::max(0., std::ceil(span) - 1));
            }
            result.clears = std::max(result.clears, opens);
        }
    }
    return result;
}

} // namespace sim
