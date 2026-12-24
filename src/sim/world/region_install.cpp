#include "worldgen/hybrid_search.hpp"
#include "sim/simulation.hpp"

#include "worldgen/connectivity.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace sim {

std::vector<Simulation::GeneratedSystemRef> Simulation::install_generated_region(
    const worldgen::World& region, GeneratedRegionProfile profile, std::span<const GeneratedRegionEntry> entries) {
    const auto positive = [](double value) { return travel::valid_quantity(value) && value > 0; };
    if (!positive(profile.star_mass) || !positive(profile.star_radius) ||
        !positive(profile.beacon_orbit_radius) || profile.beacon_orbit_radius <= profile.star_radius ||
        !positive(profile.activation_radius) || !positive(profile.safe_exit_radius) ||
        profile.safe_exit_radius > profile.activation_radius || !positive(profile.link_ly_per_second) ||
        !profile.galaxy_rows || !std::isfinite(profile.galaxy_origin.x) || !std::isfinite(profile.galaxy_origin.y) ||
        !std::isfinite(profile.galaxy_lane_spacing.x) || !std::isfinite(profile.galaxy_lane_spacing.y))
        throw std::invalid_argument("invalid generated region profile");
    static_cast<void>(worldgen::analyze(region));
    for (const auto& [entity, warp] : std::as_const(world_entities()).view<WarpExecution>()) {
        if (warp.state != WarpState::Idle) throw std::logic_error("cannot install a region during travel");
    }

    WorldRegistry::Insertion insertion(world_entities());
    WorldUniverse next(world_entities(), universe_state);
    auto serial = next_entity_id;
    const auto allocate_id = [&] { return claim_entity_id(serial); };
    auto& graph = next.navigation_network;
    std::vector<GeneratedSystemRef> result;
    std::map<std::uint32_t, std::size_t> galleries;
    std::map<spatial::Id, std::uint32_t> nodes;
    std::map<spatial::Id, std::uint32_t> source_galaxies;
    for (const auto& item : region.systems) {
        if (!spatial::valid(item.location.point) || item.name.empty()) throw std::invalid_argument("generated system");
        if (!galleries.contains(item.galaxy)) {
            galleries.emplace(item.galaxy, next.galaxies.size());
            WorldGalaxy galaxy;
            galaxy.id = allocate_id();
            galaxy.name = "Generated region " + std::to_string(item.galaxy);
            // Не помещаем учебные галактики поверх Млечного Пути на общей карте.
            const auto lane = next.galaxies.size();
            galaxy.universe_position_ly = profile.galaxy_origin + Vec2{
                profile.galaxy_lane_spacing.x * static_cast<double>(lane),
                profile.galaxy_lane_spacing.y * static_cast<double>(lane % profile.galaxy_rows)};
            if (!std::isfinite(galaxy.universe_position_ly.x) || !std::isfinite(galaxy.universe_position_ly.y))
                throw std::invalid_argument("generated galaxy position out of range");

            next.galaxies.push_back(std::move(galaxy));
        }
        StarSystem system;
        system.id = allocate_id();
        system.name = item.name;
        system.interstellar_position_ly = {item.location.point.x, item.location.point.y};

        CelestialBody star;
        star.id = allocate_id();
        star.type = CelestialBodyType::Star;
        star.name = item.name + " star";
        star.mass = profile.star_mass;
        star.radius = profile.star_radius;
        star.color = {255, 216, 161};
        star.body.mass = star.mass;
        system.celestial_bodies.push_back(star);

        NavigationBeacon beacon;
        beacon.id = allocate_id();
        beacon.name = item.name + " beacon";
        beacon.type = NavigationBeaconType::Interstellar;
        beacon.parent_body_id = star.id;
        beacon.activation_radius = profile.activation_radius;
        beacon.safe_exit_radius = profile.safe_exit_radius;
        beacon.orbit.semi_major_axis = profile.beacon_orbit_radius;
        beacon.body.position = {profile.beacon_orbit_radius, 0};
        system.navigation_beacons.push_back(beacon);
        orbital_motion.update(system, clock.time());

        const auto node = allocate_id();
        graph.add_node({node, beacon.id});
        nodes.emplace(item.location.id, node);
        source_galaxies.emplace(item.location.id, item.galaxy);
        result.push_back({item.location.id, system.id, beacon.id});
        next.galaxies[galleries.at(item.galaxy)].star_systems.emplace_back(world_entities(), std::move(system));
    }
    std::map<std::uint32_t, std::uint32_t> installations;
    const auto gate_at = [&](std::uint32_t node) {
        auto [it, added] = installations.try_emplace(node);
        if (added) it->second = allocate_id();
        return it->second;
    };
    for (const auto& link : region.connections) {
        if (source_galaxies.at(link.a) != source_galaxies.at(link.b)) {
            throw std::invalid_argument("generated connection crosses galaxies without an explicit entry");
        }
        if (!travel::valid_quantity(link.distance_squared)) throw std::invalid_argument("generated connection");
        RouteEdge edge;
        edge.estimated_time = std::max(1.0, std::sqrt(link.distance_squared) / profile.link_ly_per_second);
        edge.distance_light_years = std::sqrt(link.distance_squared);
        edge.distance = edge.distance_light_years * constants::light_year;
        if (!travel::valid_quantity(edge.distance) || !travel::valid_quantity(edge.estimated_time)) {
            throw std::invalid_argument("generated connection exceeds time or distance range");
        }
        edge.type = RouteEdgeType::Interstellar;
        edge.available = link.enabled;
        edge.name = "Generated gate";
        if (link.a_to_b) {
            edge.from_node_id = nodes.at(link.a);
            edge.to_node_id = nodes.at(link.b);
            edge.departure_gate_id = gate_at(edge.from_node_id);
            edge.arrival_gate_id = gate_at(edge.to_node_id);
            graph.add_edge(edge);
        }
        if (link.b_to_a) {
            edge.from_node_id = nodes.at(link.b);
            edge.to_node_id = nodes.at(link.a);
            edge.departure_gate_id = gate_at(edge.from_node_id);
            edge.arrival_gate_id = gate_at(edge.to_node_id);
            graph.add_edge(edge);
        }
    }
    for (const auto& entry : entries) {
        const auto* departure = find_beacon(entry.departure_beacon);
        const auto* source = route_graph().find_node_by_beacon(entry.departure_beacon);
        const auto target = nodes.find(entry.target_source_id);
        if (!departure || departure->type != NavigationBeaconType::Interstellar || !source ||
            target == nodes.end() || source_galaxies.at(entry.target_source_id) != entry.target_galaxy ||
            !positive(entry.seconds) || !travel::valid_quantity(entry.distance_ly) ||
            !travel::valid_quantity(entry.risk) || !travel::valid_quantity(entry.use.fuel_kg) ||
            !travel::valid_quantity(entry.use.energy_j) ||
            !std::isfinite(entry.distance_ly * constants::light_year))
            throw std::invalid_argument("invalid generated region entry");
        RouteEdge gate;
        gate.from_node_id = source->id;
        gate.to_node_id = target->second;
        gate.estimated_time = entry.seconds;
        gate.distance_light_years = entry.distance_ly;
        gate.distance = entry.distance_ly * constants::light_year;
        gate.risk = entry.risk;
        gate.travel_use = entry.use;
        gate.departure_gate_id = gate_at(gate.from_node_id);
        gate.arrival_gate_id = gate_at(gate.to_node_id);
        gate.type = RouteEdgeType::Intergalactic;
        gate.name = "Generated region entry " + std::to_string(entry.target_galaxy);
        graph.add_edge(gate);
        if (entry.reverse) {
            std::swap(gate.from_node_id, gate.to_node_id);
            std::swap(gate.departure_gate_id, gate.arrival_gate_id);
            graph.add_edge(gate);
        }
    }
    // Снимок публикуется только после подготовки индекса и всей топологии.
    auto lookup = build_world_lookup(next);
    auto schedule = orbits;
    for (const auto& added : result) schedule.append(lookup.systems.at(added.system_id));
    register_gates(graph);
    static_assert(std::is_nothrow_move_assignable_v<WorldUniverse>);
    static_assert(std::is_nothrow_move_assignable_v<WorldLookup>);
    universe_state = std::move(next);
    world_lookup = std::move(lookup);
    orbits = std::move(schedule);
    next_entity_id = serial;
    insertion.commit();
    return result;
}

} // namespace sim
