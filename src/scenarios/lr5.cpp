#include "sim/models/construction.hpp"
#include "scenarios/lr5_parameters.hpp"
#include "scenarios/lr5.hpp"
#include "sim/agents/agent_simulation.hpp"

#include "sim/physics/constants.hpp"
#include "sim/world/orbital_motion.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>

namespace scenarios {

namespace {
using namespace sim;

Orbit make_orbit(
    double semi_major_axis,
    double eccentricity,
    double phase,
    double argument = 0.0
) {
    Orbit orbit;
    orbit.semi_major_axis = semi_major_axis;
    orbit.eccentricity = eccentricity;
    orbit.initial_true_anomaly = phase;
    orbit.argument_of_periapsis = argument;
    return orbit;
}

enum class StationModel {
    SaturnComplex,
    TrappistResearch,
    AndromedaBastion
};

std::uint32_t station_identity(StationModel model) {
    switch (model) {
        case StationModel::SaturnComplex: return lr5_solar_station;
        case StationModel::TrappistResearch: return lr5_trappist_station;
        case StationModel::AndromedaBastion: return lr5_andromeda_station;
    }
    throw std::logic_error("LR-5 unknown station role");
}


struct Lr5Builder {
    Universe universe_state;
    OrbitalMotionSystem orbital_motion;
    std::shared_ptr<PrototypeCatalog> catalog = std::make_shared<PrototypeCatalog>();
    WorldDefinition scene;
    std::uint32_t next_entity_id = 1;
    std::uint32_t solar_system_id{};
    std::uint32_t active_star_system_id{};
    std::uint32_t saturn_body_id{};
    std::uint32_t pan_body_id{};
    static constexpr std::uint32_t trappist_system_id = 35, trappist_station_body = 40;
    static constexpr std::uint32_t andromeda_system_id = 53, andromeda_station_body = 56;
    void initialize_universe();
    void initialize_solar_system(Galaxy&);
    void initialize_trappist_system(Galaxy&);
    void initialize_andromeda_system(Galaxy&);
    void initialize_navigation_graph(Universe&);
    void initialize_stations();
    ModelPlacement create_station(StationModel, std::uint32_t, std::uint32_t, const Orbit&);
    void initialize_spacecrafts();

    std::uint32_t next_id() {
        // Диапазон каталога станций и кораблей не зависит от числа узлов и ворот.
        if (next_entity_id == lr5_solar_station) next_entity_id = lr5_andromeda_ship + 1;
        return next_entity_id++;
    }
    std::uint32_t add_body(StarSystem& system, const std::string& name,
                              CelestialBodyType type,
                              std::optional<std::uint32_t> parent_body_id,
                              double mass,
                              double radius,
                              Orbit orbit,
                              RgbColor color) {
        CelestialBody body;
        body.id = next_id();
        body.name = name;
        body.type = type;
        body.parent_body_id = parent_body_id;
        body.mass = mass;
        body.radius = radius;
        body.orbit = orbit;
        body.body.mass = mass;
        body.body.inertia = std::max(1.0, 0.4 * mass * radius * radius);
        body.color = color;
        system.celestial_bodies.push_back(body);
        return body.id;
    }

    std::uint32_t add_beacon(StarSystem& system, const std::string& name,
                                std::uint32_t parent_body_id,
                                double orbital_radius,
                                double phase,
                                double activation_radius,
                                double safe_exit_radius,
                                NavigationBeaconType type = NavigationBeaconType::Local) {
        NavigationBeacon beacon;
        beacon.id = next_id();
        beacon.name = name;
        beacon.parent_body_id = parent_body_id;
        beacon.type = type;
        beacon.orbit = make_orbit(orbital_radius, 0.0, phase);
        beacon.activation_radius = activation_radius;
        beacon.safe_exit_radius = safe_exit_radius;
        system.navigation_beacons.push_back(beacon);
        return beacon.id;
    }

};

void Lr5Builder::initialize_universe() {
    Galaxy milky_way;
    milky_way.id = next_id();
    milky_way.name = "Milky Way";
    milky_way.universe_position_ly = {0.0, 0.0};

    initialize_solar_system(milky_way);
    initialize_trappist_system(milky_way);

    for (StarSystem& system : milky_way.star_systems) {
        orbital_motion.update(system, 0.0);
    }

    universe_state.galaxies.push_back(milky_way);

    Galaxy andromeda;
    andromeda.id = next_id();
    andromeda.name = "Andromeda";
    andromeda.universe_position_ly = {2.54e6, 0.0};

    initialize_andromeda_system(andromeda);

    for (StarSystem& system : andromeda.star_systems) {
        orbital_motion.update(system, 0.0);
    }

    universe_state.galaxies.push_back(andromeda);

    initialize_navigation_graph(universe_state);

    for (Galaxy& galaxy : universe_state.galaxies) {
        for (StarSystem& system : galaxy.star_systems) {
            orbital_motion.update(system, 0.0);
        }
    }
}

void Lr5Builder::initialize_solar_system(Galaxy& galaxy) {
    StarSystem system;
    system.id = next_id();
    system.name = "Solar System";
    system.interstellar_position_ly = {0.0, 0.0};
    solar_system_id = system.id;
    active_star_system_id = system.id;

    const std::uint32_t sun_body_id = add_body(system,
        "Sun",
        CelestialBodyType::Star,
        {},
        scenarios::lr5_parameters::solar_mass,
        scenarios::lr5_parameters::solar_radius,
        {},
        {255, 216, 120}
    );
    const std::uint32_t mercury = add_body(system, "Mercury", CelestialBodyType::Planet, sun_body_id,
        3.3011e23, 2.4397e6, make_orbit(57.909e9, 0.2056, 0.1), {170, 160, 145});
    const std::uint32_t venus = add_body(system, "Venus", CelestialBodyType::Planet, sun_body_id,
        4.8675e24, 6.0518e6, make_orbit(108.21e9, 0.0068, 1.2), {220, 185, 120});
    const std::uint32_t earth = add_body(system, "Earth", CelestialBodyType::Planet, sun_body_id,
        5.97237e24, 6.371e6, make_orbit(149.598e9, 0.0167, 2.0), {95, 150, 255});
    add_body(system, "Moon", CelestialBodyType::Satellite, earth,
        7.342e22, 1.7374e6, make_orbit(384.4e6, 0.0549, 0.4), {190, 190, 185});
    const std::uint32_t mars = add_body(system, "Mars", CelestialBodyType::Planet, sun_body_id,
        6.4171e23, 3.3895e6, make_orbit(227.956e9, 0.0934, 2.8), {210, 100, 70});
    add_body(system, "Phobos", CelestialBodyType::Satellite, mars,
        1.0659e16, 11.1e3, make_orbit(9.376e6, 0.0151, 0.2), {150, 135, 120});
    add_body(system, "Deimos", CelestialBodyType::Satellite, mars,
        1.4762e15, 6.2e3, make_orbit(23.463e6, 0.00033, 1.8), {155, 140, 125});
    const std::uint32_t jupiter = add_body(system, "Jupiter", CelestialBodyType::Planet, sun_body_id,
        1.898e27, 69.911e6, make_orbit(778.479e9, 0.0489, 3.3), {215, 170, 125});
    add_body(system, "Io", CelestialBodyType::Satellite, jupiter,
        8.93e22, 1.821e6, make_orbit(421.7e6, 0.0041, 0.8), {230, 205, 95});
    add_body(system, "Europa", CelestialBodyType::Satellite, jupiter,
        4.8e22, 1.5608e6, make_orbit(671.1e6, 0.009, 1.7), {190, 195, 205});
    add_body(system, "Ganymede", CelestialBodyType::Satellite, jupiter,
        1.4819e23, 2.634e6, make_orbit(1.0704e9, 0.0013, 2.6), {175, 160, 140});
    add_body(system, "Callisto", CelestialBodyType::Satellite, jupiter,
        1.0759e23, 2.410e6, make_orbit(1.8827e9, 0.0074, 3.1), {135, 125, 115});
    saturn_body_id = add_body(system, "Saturn", CelestialBodyType::Planet, sun_body_id,
        scenarios::lr5_parameters::saturn_mass, scenarios::lr5_parameters::saturn_mean_radius,
        make_orbit(1.4335e12, 0.0565, 4.2), {220, 190, 130});
    pan_body_id = add_body(system, "Pan", CelestialBodyType::Satellite, saturn_body_id,
        scenarios::lr5_parameters::pan_mass, scenarios::lr5_parameters::pan_mean_radius,
        make_orbit(scenarios::lr5_parameters::pan_orbital_radius, 0.0, 0.0), {180, 165, 130});
    add_body(system, "Titan", CelestialBodyType::Satellite, saturn_body_id,
        1.3452e23, 2.5747e6, make_orbit(1.22187e9, 0.0288, 2.2), {205, 155, 90});
    add_body(system, "Enceladus", CelestialBodyType::Satellite, saturn_body_id,
        1.08e20, 252.1e3, make_orbit(237.948e6, 0.0047, 1.3), {210, 230, 245});
    const std::uint32_t uranus = add_body(system, "Uranus", CelestialBodyType::Planet, sun_body_id,
        8.681e25, 25.362e6, make_orbit(2.870972e12, 0.0463, 5.0), {120, 215, 225});
    add_body(system, "Titania", CelestialBodyType::Satellite, uranus,
        3.527e21, 788.9e3, make_orbit(435.91e6, 0.0011, 0.5), {170, 170, 165});
    add_body(system, "Oberon", CelestialBodyType::Satellite, uranus,
        3.014e21, 761.4e3, make_orbit(583.52e6, 0.0014, 2.1), {150, 145, 140});
    const std::uint32_t neptune = add_body(system, "Neptune", CelestialBodyType::Planet, sun_body_id,
        1.024e26, 24.622e6, make_orbit(4.5e12, 0.0086, 5.7), {75, 120, 235});
    add_body(system, "Triton", CelestialBodyType::Satellite, neptune,
        2.14e22, 1.353e6, make_orbit(354.759e6, 0.000016, 1.1), {185, 205, 225});
    add_body(system, "Asteroid Belt", CelestialBodyType::AsteroidBelt, sun_body_id,
        0.0, 80.0e9, make_orbit(414.0e9, 0.10, 0.0), {165, 135, 95});

    add_beacon(system, "Mercury: beacon 1", mercury, 80.0e6, 0.0, 60.0e6, 15.0e6);
    add_beacon(system, "Venus: beacon 1", venus, 160.0e6, 0.4, 100.0e6, 25.0e6);
    add_beacon(system, "Earth: beacon 1", earth, 180.0e6, 0.8, 120.0e6, 30.0e6);
    add_beacon(system, "Mars: beacon 1", mars, 140.0e6, 1.2, 100.0e6, 25.0e6);
    add_beacon(system, "Jupiter: beacon 1", jupiter, 2.6e9, 1.6, 900.0e6, 120.0e6);
    add_beacon(system,
        "Saturn: beacon 1",
        saturn_body_id,
        scenarios::lr5_parameters::pan_orbital_radius + 40'000.0,
        206'000.0 / scenarios::lr5_parameters::pan_orbital_radius,
        120'000.0,
        10'000.0
    );
    add_beacon(system, "Uranus: beacon 1", uranus, 900.0e6, 2.4, 350.0e6, 80.0e6);
    add_beacon(system, "Neptune: beacon 1", neptune, 700.0e6, 2.8, 300.0e6, 70.0e6);
    add_beacon(system,
        "Solar System: interstellar beacon 1",
        sun_body_id,
        50.0 * constants::astronomical_unit,
        0.35,
        800'000'000.0,
        120'000'000.0,
        NavigationBeaconType::Interstellar
    );

    galaxy.star_systems.push_back(system);
}

void Lr5Builder::initialize_trappist_system(Galaxy& galaxy) {
    StarSystem system;
    system.id = next_id();
    system.name = "TRAPPIST-1";
    system.interstellar_position_ly = {40.5, 0.0};
    system.asteroid_field = {
        75, 100, 4.0, 12.0, 1'600.0, 3'200.0, 12.0, 55.0,
        0.20, 0.35, 0.45, 1'000.0, 12'000.0, 25'000.0, 8'000.0, 0.5, 4
    };

    const auto earth_masses = [](double value) {
        return value * scenarios::lr5_parameters::earth_mass;
    };
    const auto earth_radii = [](double value) {
        return value * scenarios::lr5_parameters::earth_radius;
    };
    const auto astronomical_units = [](double value) {
        return value * constants::astronomical_unit;
    };

    const std::uint32_t star = add_body(system,
        "TRAPPIST-1",
        CelestialBodyType::Star,
        {},
        0.0898 * scenarios::lr5_parameters::solar_mass,
        0.1192 * scenarios::lr5_parameters::solar_radius,
        {},
        {255, 95, 65}
    );

    const std::uint32_t trappist_b = add_body(system,
        "TRAPPIST-1 b",
        CelestialBodyType::Planet,
        star,
        earth_masses(1.374),
        earth_radii(1.116),
        make_orbit(astronomical_units(0.01154), 0.006, 0.15, 0.05),
        {190, 120, 85}
    );
    const std::uint32_t trappist_c = add_body(system,
        "TRAPPIST-1 c",
        CelestialBodyType::Planet,
        star,
        earth_masses(1.308),
        earth_radii(1.097),
        make_orbit(astronomical_units(0.01580), 0.007, 1.05, 0.12),
        {155, 125, 105}
    );
    const std::uint32_t trappist_d = add_body(system,
        "TRAPPIST-1 d",
        CelestialBodyType::Planet,
        star,
        earth_masses(0.388),
        earth_radii(0.788),
        make_orbit(astronomical_units(0.02227), 0.008, 2.10, 0.20),
        {150, 145, 135}
    );
    const std::uint32_t trappist_e = add_body(system,
        "TRAPPIST-1 e",
        CelestialBodyType::Planet,
        star,
        earth_masses(0.692),
        earth_radii(0.920),
        make_orbit(astronomical_units(0.02925), 0.005, 3.05, 0.28),
        {120, 150, 170}
    );
    const std::uint32_t trappist_f = add_body(system,
        "TRAPPIST-1 f",
        CelestialBodyType::Planet,
        star,
        earth_masses(1.039),
        earth_radii(1.045),
        make_orbit(astronomical_units(0.03849), 0.010, 4.00, 0.36),
        {145, 155, 165}
    );
    const std::uint32_t trappist_g = add_body(system,
        "TRAPPIST-1 g",
        CelestialBodyType::Planet,
        star,
        earth_masses(1.321),
        earth_radii(1.129),
        make_orbit(astronomical_units(0.04683), 0.002, 4.85, 0.44),
        {125, 155, 180}
    );
    const std::uint32_t trappist_h = add_body(system,
        "TRAPPIST-1 h",
        CelestialBodyType::Planet,
        star,
        earth_masses(0.326),
        earth_radii(0.755),
        make_orbit(astronomical_units(0.06189), 0.006, 5.55, 0.52),
        {95, 110, 130}
    );

    add_beacon(system,
        "TRAPPIST-1: interstellar beacon 1",
        star,
        astronomical_units(0.09),
        0.2,
        30'000'000.0,
        8'000'000.0,
        NavigationBeaconType::Interstellar
    );

    add_beacon(system, "TRAPPIST-1 b: beacon 1", trappist_b, earth_radii(1.116) * 8.0,
        0.4, 5'000'000.0, 2'000'000.0);
    add_beacon(system, "TRAPPIST-1 c: beacon 1", trappist_c, earth_radii(1.097) * 9.0,
        0.9, 5'500'000.0, 2'200'000.0);
    add_beacon(system, "TRAPPIST-1 d: beacon 1", trappist_d, earth_radii(0.788) * 10.0,
        1.4, 6'000'000.0, 2'400'000.0);
    add_beacon(system, "TRAPPIST-1 e: beacon 1", trappist_e, earth_radii(0.920) * 12.0,
        1.9, 8'000'000.0, 3'000'000.0);
    add_beacon(system, "TRAPPIST-1 f: beacon 1", trappist_f, earth_radii(1.045) * 14.0,
        2.4, 9'000'000.0, 3'500'000.0);
    add_beacon(system, "TRAPPIST-1 g: beacon 1", trappist_g, earth_radii(1.129) * 16.0,
        2.9, 10'000'000.0, 4'000'000.0);
    add_beacon(system, "TRAPPIST-1 h: beacon 1", trappist_h, earth_radii(0.755) * 20.0,
        3.4, 12'000'000.0, 5'000'000.0);

    galaxy.star_systems.push_back(system);
}

void Lr5Builder::initialize_andromeda_system(Galaxy& galaxy) {
    StarSystem system;
    system.id = next_id();
    system.name = "Andromeda Gateway";
    system.interstellar_position_ly = {0.0, 0.0};
    system.asteroid_field = {
        35, 50, 18.0, 45.0, 900.0, 2'600.0, 35.0, 120.0,
        0.10, 0.45, 0.45, 1'000.0, 12'000.0, 25'000.0, 8'000.0, 0.5, 4
    };

    const auto astronomical_units = [](double value) {
        return value * constants::astronomical_unit;
    };

    const std::uint32_t star = add_body(system,
        "Andromeda Gateway",
        CelestialBodyType::Star,
        {},
        1.12 * scenarios::lr5_parameters::solar_mass,
        1.25 * scenarios::lr5_parameters::solar_radius,
        {},
        {180, 210, 255}
    );
    const std::uint32_t inner = add_body(system,
        "Andromeda Gateway b",
        CelestialBodyType::Planet,
        star,
        0.8 * scenarios::lr5_parameters::earth_mass,
        0.9 * scenarios::lr5_parameters::earth_radius,
        make_orbit(astronomical_units(0.62), 0.04, 0.5),
        {150, 145, 135}
    );
    const std::uint32_t middle = add_body(system,
        "Andromeda Gateway c",
        CelestialBodyType::Planet,
        star,
        2.1 * scenarios::lr5_parameters::earth_mass,
        1.35 * scenarios::lr5_parameters::earth_radius,
        make_orbit(astronomical_units(1.35), 0.08, 2.1),
        {110, 160, 205}
    );
    const std::uint32_t outer = add_body(system,
        "Andromeda Gateway d",
        CelestialBodyType::Planet,
        star,
        8.0 * scenarios::lr5_parameters::earth_mass,
        3.0 * scenarios::lr5_parameters::earth_radius,
        make_orbit(astronomical_units(3.7), 0.12, 4.3),
        {115, 120, 190}
    );

    add_beacon(system,
        "Andromeda Gateway: interstellar beacon 1",
        star,
        astronomical_units(6.0),
        0.35,
        1.0e9,
        140.0e6,
        NavigationBeaconType::Interstellar
    );
    add_beacon(system, "Andromeda Gateway b: beacon 1", inner, 160.0e6, 0.6, 120.0e6, 30.0e6);
    add_beacon(system, "Andromeda Gateway c: beacon 1", middle, 240.0e6, 1.3, 160.0e6, 40.0e6);
    add_beacon(system, "Andromeda Gateway d: beacon 1", outer, 900.0e6, 2.4, 350.0e6, 80.0e6);

    galaxy.star_systems.push_back(system);
}

void Lr5Builder::initialize_navigation_graph(Universe& universe) {
    NavigationNetwork& graph = universe.navigation_network;

    graph.clear();

    for (const Galaxy& galaxy : universe.galaxies) {
        for (const StarSystem& system : galaxy.star_systems) {
            for (const NavigationBeacon& beacon : system.navigation_beacons) {
                graph.add_node({next_id(), beacon.id});
            }
        }
    }

    const auto find_beacon_by_id = [&](std::uint32_t id) -> const NavigationBeacon* {
        for (const auto& galaxy : universe.galaxies) for (const auto& system : galaxy.star_systems)
            if (const auto* beacon = sim::find_navigation_beacon(system, id)) return beacon;
        return nullptr;
    };
    const auto add_edge_pair = [&](std::uint32_t left_id,
                                   std::uint32_t right_id,
                                   RouteEdgeType type,
                                   const std::string& name,
                                   double speed,
                                   double risk,
                                   double distance_light_years = 0.0) {
        const NavigationBeacon* left_beacon = find_beacon_by_id(left_id);
        const NavigationBeacon* right_beacon = find_beacon_by_id(right_id);

        if (!left_beacon || !right_beacon) {
            throw std::logic_error("Ребро графа ссылается на неизвестный маяк");
        }

        const RouteNode* left_node = graph.find_node_by_beacon(left_beacon->id);
        const RouteNode* right_node = graph.find_node_by_beacon(right_beacon->id);

        if (!left_node || !right_node) {
            throw std::logic_error("Для маяка не создан узел графа");
        }

        const double distance = distance_light_years > 0.0
            ? distance_light_years * constants::light_year
            : (right_beacon->body.position - left_beacon->body.position).length();
        const double estimated_time = distance_light_years > 0.0
            ? (type == RouteEdgeType::Intergalactic ? 240.0 : distance_light_years * 3.0)
            : std::max(8.0, distance / speed);

        RouteEdge forward;
        forward.from_node_id = left_node->id;
        forward.to_node_id = right_node->id;
        forward.estimated_time = estimated_time;
        forward.risk = risk;
        forward.distance = distance;
        forward.distance_light_years = distance_light_years;
        forward.name = name;
        forward.type = type;
        if (type == RouteEdgeType::Intergalactic) {
            forward.departure_gate_id = next_id();
            forward.arrival_gate_id = next_id();
        } else {
            forward.travel_use.energy_j = estimated_time * 1.0e6;
        }


        RouteEdge backward = forward;
        std::swap(backward.departure_gate_id, backward.arrival_gate_id);
        backward.from_node_id = right_node->id;
        backward.to_node_id = left_node->id;

        graph.add_edge(forward);
        graph.add_edge(backward);
    };

    add_edge_pair(26, 27,
        RouteEdgeType::Standard, "Mercury-Venus standard corridor", 2.5e10, 0.07);
    add_edge_pair(27, 28,
        RouteEdgeType::Standard, "Venus-Earth standard corridor", 2.5e10, 0.07);
    add_edge_pair(28, 29,
        RouteEdgeType::Standard, "Earth-Mars standard corridor", 2.5e10, 0.08);
    add_edge_pair(29, 30,
        RouteEdgeType::Standard, "Mars-Jupiter standard corridor", 2.5e10, 0.14);
    add_edge_pair(30, 31,
        RouteEdgeType::Standard, "Jupiter-Saturn standard corridor", 2.5e10, 0.15);
    add_edge_pair(31, 32,
        RouteEdgeType::Standard, "Saturn-Uranus standard corridor", 2.5e10, 0.17);
    add_edge_pair(32, 33,
        RouteEdgeType::Standard, "Uranus-Neptune standard corridor", 2.5e10, 0.18);
    add_edge_pair(28, 31,
        RouteEdgeType::Express, "Earth-Saturn express corridor", 5.0e10, 0.75);
    add_edge_pair(29, 31,
        RouteEdgeType::Safe, "Mars-Saturn safe corridor", 2.0e10, 0.10);
    add_edge_pair(33, 34,
        RouteEdgeType::Standard, "Neptune-Solar interstellar beacon corridor", 2.5e10, 0.20);
    add_edge_pair(31, 34,
        RouteEdgeType::Risky, "Saturn-Solar interstellar beacon express", 4.5e10, 0.55);

    add_edge_pair(34, 44,
        RouteEdgeType::Interstellar, "Solar-TRAPPIST-1 interstellar corridor", 1.0, 0.35, 40.5);

    add_edge_pair(44, 51,
        RouteEdgeType::Standard, "TRAPPIST-1 outer entry corridor", 2.5e10, 0.12);
    add_edge_pair(51, 50,
        RouteEdgeType::Standard, "TRAPPIST-1 h-g corridor", 2.5e10, 0.10);
    add_edge_pair(50, 49,
        RouteEdgeType::Standard, "TRAPPIST-1 g-f corridor", 2.5e10, 0.09);
    add_edge_pair(49, 48,
        RouteEdgeType::Standard, "TRAPPIST-1 f-e corridor", 2.5e10, 0.08);
    add_edge_pair(48, 47,
        RouteEdgeType::Standard, "TRAPPIST-1 e-d corridor", 2.5e10, 0.08);
    add_edge_pair(47, 46,
        RouteEdgeType::Standard, "TRAPPIST-1 d-c corridor", 2.5e10, 0.09);
    add_edge_pair(46, 45,
        RouteEdgeType::Standard, "TRAPPIST-1 c-b corridor", 2.5e10, 0.10);
    add_edge_pair(44, 48,
        RouteEdgeType::Risky, "TRAPPIST-1 fast inner corridor", 4.5e10, 0.45);
    add_edge_pair(51, 48,
        RouteEdgeType::Safe, "TRAPPIST-1 scientific safe corridor", 1.8e10, 0.05);
    add_edge_pair(48, 45,
        RouteEdgeType::Express, "TRAPPIST-1 inner express corridor", 4.0e10, 0.30);

    add_edge_pair(34, 58,
        RouteEdgeType::Intergalactic, "Milky Way-Andromeda gateway corridor",
        1.0, 0.70, 2.54e6);
    add_edge_pair(58, 61,
        RouteEdgeType::Standard, "Andromeda outer entry corridor", 2.5e10, 0.16);
    add_edge_pair(61, 60,
        RouteEdgeType::Standard, "Andromeda d-c corridor", 2.5e10, 0.12);
    add_edge_pair(60, 59,
        RouteEdgeType::Standard, "Andromeda c-b corridor", 2.5e10, 0.10);
    add_edge_pair(58, 60,
        RouteEdgeType::Safe, "Andromeda gateway safe corridor", 1.8e10, 0.05);
}


ModelPlacement Lr5Builder::create_station(
    StationModel station_class,
    std::uint32_t system_id,
    std::uint32_t parent_body_id,
    const Orbit& orbit
) {
    std::string name;
    double width, height, dry_mass, fuel, shield_radius;
    std::vector<StationCollider> colliders;
    std::vector<DockingPort> ports;
    if (station_class == StationModel::SaturnComplex) {
        name = "Saturn Orbital Complex";
        width = 1'400.0;
        height = 800.0;
        dry_mass = 12.0e9;
        fuel = 1.0e9;
        shield_radius = 1'800.0;
        colliders = {
        {{0.0, 0.0}, 260.0},
        {{-330.0, 0.0}, 235.0},
        {{330.0, 0.0}, 235.0},
        {{-360.0, -250.0}, 145.0},
        {{-360.0, 250.0}, 145.0},
        {{360.0, -250.0}, 145.0},
        {{360.0, 250.0}, 145.0},
        {{-640.0, -200.0}, 50.0},
        {{-640.0, 190.0}, 50.0},
        {{600.0, -200.0}, 50.0},
        {{600.0, 190.0}, 50.0},
        {{-15.0, -310.0}, 55.0},
        {{-15.0, 310.0}, 55.0}
        };
        ports = {
        {0, "S-1", DockClass::Small, {-680.0, -195.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
        {1, "S-2", DockClass::Small, {-680.0, 195.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
        {2, "S-3", DockClass::Small, {-140.0, -250.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
        {3, "S-4", DockClass::Small, {95.0, -250.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
        {4, "S-5", DockClass::Small, {-140.0, 240.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
        {5, "S-6", DockClass::Small, {103.0, 240.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
        {6, "M-1", DockClass::Medium, {-630.0, -7.0}, {-1.0, 0.0}, 250.0, 60.0, 300.0, {}},
        {7, "M-2", DockClass::Medium, {-18.0, 340.0}, {0.0, 1.0}, 250.0, 60.0, 300.0, {}},
        {8, "M-3", DockClass::Medium, {-18.0, -330.0}, {0.0, -1.0}, 250.0, 60.0, 300.0, {}},
        {9, "H-1", DockClass::Heavy, {680.0, 0.0}, {1.0, 0.0}, 1'000.0, 180.0, 900.0, {}}
        };
    } else if (station_class == StationModel::TrappistResearch) {
        name = "TRAPPIST-1 E Research Complex";
        width = 1'000.0;
        height = 600.0;
        dry_mass = 6.0e9;
        fuel = 0.6e9;
        shield_radius = 1'400.0;
        colliders = {
            {{-260.0, 0.0}, 170.0}, {{0.0, 0.0}, 210.0},
            {{250.0, 0.0}, 165.0}, {{0.0, 220.0}, 95.0},
            {{0.0, -220.0}, 95.0}
        };
        ports = {
            {0, "S-1", DockClass::Small, {-480.0, 160.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {1, "S-2", DockClass::Small, {-480.0, -160.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {2, "S-3", DockClass::Small, {0.0, 290.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
            {3, "S-4", DockClass::Small, {0.0, -290.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
            {4, "M-1", DockClass::Medium, {490.0, 0.0}, {1.0, 0.0}, 250.0, 60.0, 300.0, {}},
            {5, "M-2", DockClass::Medium, {-490.0, 0.0}, {-1.0, 0.0}, 250.0, 60.0, 300.0, {}}
        };
    } else {
        name = "Andromeda Gateway Bastion";
        width = 2'000.0;
        height = 1'100.0;
        dry_mass = 30.0e9;
        fuel = 3.0e9;
        shield_radius = 2'800.0;
        colliders = {
            {{-600.0, 0.0}, 320.0}, {{-250.0, 0.0}, 390.0},
            {{170.0, 0.0}, 410.0}, {{590.0, 0.0}, 300.0},
            {{-150.0, 420.0}, 150.0}, {{-150.0, -420.0}, 150.0}
        };
        ports = {
            {0, "S-1", DockClass::Small, {-950.0, 300.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {1, "S-2", DockClass::Small, {-950.0, -300.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {2, "S-3", DockClass::Small, {-150.0, 540.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
            {3, "S-4", DockClass::Small, {-150.0, -540.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
            {4, "M-1", DockClass::Medium, {350.0, 540.0}, {0.0, 1.0}, 250.0, 60.0, 300.0, {}},
            {5, "M-2", DockClass::Medium, {350.0, -540.0}, {0.0, -1.0}, 250.0, 60.0, 300.0, {}},
            {6, "H-1", DockClass::Heavy, {990.0, 0.0}, {1.0, 0.0}, 1'000.0, 180.0, 900.0, {}}
        };
    }

    auto model = catalog->create(name);
    model.emplace<Hull>(name, height, width, std::hypot(width, height) * 0.5);
    model.emplace<MassDefinition>(rectangular_mass(dry_mass, height, width));
    model.emplace<CollisionShape>(std::move(colliders));
    model.emplace<OrbitControlDefinition>(shield_radius);
    model.emplace<DockingPorts>(std::move(ports));
    model.emplace<MountPoints>(std::vector{socket("reserve", MountKind::Tank)});
    model.mount("reserve", publish_module(*catalog, "Station reserve", MountKind::Tank, FuelDefinition{fuel}));
    return {catalog->publish(std::move(model)), station_identity(station_class), system_id, {}, {}, 0, 0,
        {}, StationPlacement{parent_body_id, orbit, true}};
}

// Создает станции всех локальных систем
void Lr5Builder::initialize_stations() {
    Orbit saturn_orbit;
    saturn_orbit.semi_major_axis = scenarios::lr5_parameters::pan_orbital_radius;
    saturn_orbit.initial_true_anomaly = 206'000.0 / scenarios::lr5_parameters::pan_orbital_radius;
    scene.models.push_back(create_station(
        StationModel::SaturnComplex,
        solar_system_id,
        saturn_body_id,
        saturn_orbit
    ));

    Orbit trappist_orbit;
    trappist_orbit.semi_major_axis = 40.0e6;
    trappist_orbit.eccentricity = 0.002;
    trappist_orbit.initial_true_anomaly = 0.8;
    scene.models.push_back(create_station(
        StationModel::TrappistResearch,
        trappist_system_id,
        trappist_station_body,
        trappist_orbit
    ));

    Orbit andromeda_orbit;
    andromeda_orbit.semi_major_axis = 120.0e6;
    andromeda_orbit.eccentricity = 0.005;
    andromeda_orbit.initial_true_anomaly = 2.1;
    scene.models.push_back(create_station(
        StationModel::AndromedaBastion,
        andromeda_system_id,
        andromeda_station_body,
        andromeda_orbit
    ));
}

PrototypeId motor(PrototypeCatalog& catalog, std::string name, EngineRole role, double thrust,
    double impulse, double gimbal = 0, double reverse = 0.30) {
    return publish_module(catalog, name, MountKind::Engine,
        EngineSpecification{name, role, thrust, impulse, gimbal, true, reverse}, {Connection::Fuel});
}

MountPoint engine_slot(std::string name, Vec2 position) {
    return socket(std::move(name), MountKind::Engine, position, {Connection::Fuel});
}

void Lr5Builder::initialize_spacecrafts() {
    auto& models = *catalog;
    const auto warp = publish_module(models, "Warp drive", MountKind::WarpDrive,
        WarpDefinition{{1, 1, 3, 6, 0.7}, {1e9}}, {Connection::Power});
    const auto turret = publish_module(models, "Railgun mount", MountKind::Turret,
        TurretSpecification{constants::pi / 2}, {Connection::Power});
    const auto tank = [&](double capacity) {
        return publish_module(models, "Fuel tank", MountKind::Tank, FuelDefinition{capacity});
    };
    const auto hold = [&](std::uint64_t capacity) {
        return publish_module(models, "Hold", MountKind::Cargo, CargoDefinition{capacity, 0});
    };
    const auto launcher = [&](double reload) {
        return publish_module(models, "Launcher", MountKind::Launcher, LauncherDefinition{{}, reload});
    };
    const auto central = motor(models, "Central", EngineRole::Main, 700000, 450, constants::pi / 12);
    const auto left = motor(models, "Left", EngineRole::Left, 160000, 450);
    const auto right = motor(models, "Right", EngineRole::Right, 160000, 450);
    const auto small_hold = hold(1);
    auto base = models.create("Light hull");
    base.emplace<FlightControlDefinition>();
    base.emplace<MassDefinition>(rectangular_mass(28000, 30, 18));
    base.emplace<HealthDefinition>(100.0, 3e6);
    base.emplace<Sensors>(10000.0, 6000.0);
    base.emplace<MountPoints>(std::vector{
        socket("warp", MountKind::WarpDrive, {}, {Connection::Power}),
        socket("tank", MountKind::Tank), socket("cargo", MountKind::Cargo),
        socket("launcher", MountKind::Launcher),
        engine_slot("main", {-11.4, 0}), engine_slot("left", {-11.2, 4.5}), engine_slot("right", {-11.2, -4.5})
    });
    base.mount("warp", warp);
    base.mount("tank", tank(24000));
    const auto light = models.publish_set(std::move(base));
    auto propulsion = models.create("Light propulsion");
    propulsion.mount("main", central);
    propulsion.mount("left", left);
    propulsion.mount("right", right);
    const auto motors = models.publish_set(std::move(propulsion));

    auto fighter = models.create("Interceptor");
    fighter.apply(light);
    fighter.apply(motors);
    fighter.emplace<Hull>("INTERCEPTOR", 30.0, 18.0, 16.0);
    fighter.emplace<Appearance>(SpacecraftClass::Interceptor);
    fighter.emplace<CollisionShape>(std::vector<CircleCollider>{{{-5, 0}, 9}, {{7, 0}, 7}});
    fighter.mount("cargo", small_hold);
    fighter.mount("launcher", launcher(0.55));
    const auto interceptor = publish_armed(models, std::move(fighter), {8, 16, 0}, MissileSpecification{},
        MissileSpecification{400, 210, 30000, 300, 2, 10000, constants::pi, 30, false}, {});

    for (auto role : {CivilianModelRole::Coaster, CivilianModelRole::Scout, CivilianModelRole::Hauler}) {
        auto vessel = models.create("Civilian coast");
        vessel.apply(light);
        vessel.emplace<CivilianModelRole>(role);
        vessel.emplace<Hull>("Civilian coast", 30.0, 18.0, 15.0);
        vessel.emplace<Appearance>(SpacecraftClass::Interceptor);
        vessel.emplace<CollisionShape>(std::vector<CircleCollider>{{{}, 15}});
        if (role != CivilianModelRole::Coaster) vessel.apply(motors);
        if (role == CivilianModelRole::Hauler) vessel.mount("cargo", hold(8));
        models.publish(std::move(vessel));
    }

    auto cruiser = models.create("Medium cruiser");
    cruiser.emplace<FlightControlDefinition>();
    cruiser.emplace<Hull>("MEDIUM CRUISER", 250.0, 100.0, 130.0);
    cruiser.emplace<Appearance>(SpacecraftClass::MediumCruiser);
    cruiser.emplace<MassDefinition>(rectangular_mass(12e6, 250, 100));
    cruiser.emplace<HealthDefinition>(1000.0, 100e6);
    cruiser.emplace<Sensors>(25000.0, 15000.0);
    cruiser.emplace<CollisionShape>(std::vector<CircleCollider>{{{-75, 0}, 48}, {{10, 0}, 46}, {{85, 0}, 30}});
    cruiser.emplace<MountPoints>(std::vector{
        socket("warp", MountKind::WarpDrive, {}, {Connection::Power}),
        socket("tank", MountKind::Tank), socket("cargo", MountKind::Cargo),
        socket("upper", MountKind::Launcher, {0, 12}), socket("lower", MountKind::Launcher, {0, -12}),
        engine_slot("main_top", {-97, 9.5}), engine_slot("main_bottom", {-97, -8.5}),
        engine_slot("left_top", {-97, 40.5}), engine_slot("left_bottom", {-97, 27.5}),
        engine_slot("right_top", {-97, -27}), engine_slot("right_bottom", {-97, -40}),
        socket("gun_top", MountKind::Turret, {-10, 21}, {Connection::Power}),
        socket("gun_bottom", MountKind::Turret, {-10, -21}, {Connection::Power})
    });
    cruiser.mount("warp", warp);
    cruiser.mount("tank", tank(8e6));
    cruiser.mount("cargo", small_hold);
    const auto medium_launcher = launcher(0.35);
    cruiser.mount("upper", medium_launcher);
    cruiser.mount("lower", medium_launcher);
    const auto main_pair = motor(models, "Main", EngineRole::Main, 6e6, 480);
    const auto left_pair = motor(models, "Left", EngineRole::Left, 2e6, 480);
    const auto right_pair = motor(models, "Right", EngineRole::Right, 2e6, 480);
    cruiser.mount("main_top", main_pair);
    cruiser.mount("main_bottom", main_pair);
    cruiser.mount("left_top", left_pair);
    cruiser.mount("left_bottom", left_pair);
    cruiser.mount("right_top", right_pair);
    cruiser.mount("right_bottom", right_pair);
    cruiser.mount("gun_top", turret);
    cruiser.mount("gun_bottom", turret);
    const auto medium = publish_armed(models, std::move(cruiser), {40, 24, 300}, MissileSpecification{},
        MissileSpecification{400, 210, 30000, 300, 2, 25000, constants::pi, 30, false}, RailgunSpecification{});

    auto battleship = models.create("Heavy battleship");
    battleship.emplace<FlightControlDefinition>();
    battleship.emplace<Hull>("HEAVY BATTLESHIP", 800.0, 320.0, 430.0);
    battleship.emplace<Appearance>(SpacecraftClass::HeavyBattleship);
    battleship.emplace<MassDefinition>(rectangular_mass(2.2e9, 800, 320));
    battleship.emplace<HealthDefinition>(5000.0, 5e9);
    battleship.emplace<Sensors>(60000.0, 40000.0);
    battleship.emplace<CollisionShape>(std::vector<CircleCollider>{
        {{-260, 0}, 145}, {{-60, 0}, 155}, {{155, 0}, 125}, {{315, 0}, 72}
    });
    battleship.emplace<MountPoints>(std::vector{
        socket("warp", MountKind::WarpDrive, {}, {Connection::Power}), socket("tank", MountKind::Tank),
        socket("upper", MountKind::Launcher, {0, 55}), socket("lower", MountKind::Launcher, {0, -55}),
        engine_slot("center", {-355, 0}), engine_slot("main_top", {-350, 40}), engine_slot("main_bottom", {-350, -40}),
        engine_slot("left", {-355, 95}), engine_slot("right", {-355, -95}),
        socket("aft_top", MountKind::Turret, {-80, 108}, {Connection::Power}),
        socket("aft_bottom", MountKind::Turret, {-80, -108}, {Connection::Power}),
        socket("bow_top", MountKind::Turret, {120, 82}, {Connection::Power}),
        socket("bow_bottom", MountKind::Turret, {120, -82}, {Connection::Power})
    });
    battleship.mount("warp", warp);
    battleship.mount("tank", tank(1.1e9));
    const auto heavy_launcher = launcher(0.8);
    battleship.mount("upper", heavy_launcher);
    battleship.mount("lower", heavy_launcher);
    battleship.mount("center", motor(models, "Main center", EngineRole::Main, 300e6, 650, constants::pi / 36, 0.20));
    const auto main = motor(models, "Main", EngineRole::Main, 300e6, 650, 0, 0.20);
    battleship.mount("main_top", main);
    battleship.mount("main_bottom", main);
    battleship.mount("left", motor(models, "Auxiliary left", EngineRole::Left, 100e6, 650, 0, 0.20));
    battleship.mount("right", motor(models, "Auxiliary right", EngineRole::Right, 100e6, 650, 0, 0.20));
    for (auto slot : {"aft_top", "aft_bottom", "bow_top", "bow_bottom"}) battleship.mount(slot, turret);
    const auto heavy = publish_armed(models, std::move(battleship), {80, 48, 1200},
        MissileSpecification{20000, 12000, 4e6, 450, 4, 0, constants::pi / 4, 90, true},
        MissileSpecification{35000, 23000, 7e6, 480, 6, 60000, constants::pi / 4, 120, true},
        RailgunSpecification{5000, 6000, 2.5, 20, 1});

    const auto berth = [&](PrototypeId design, std::uint32_t id, std::uint32_t system,
        std::uint32_t station, std::size_t port, std::optional<std::string> name = {}) {
        scene.models.push_back({design, id, system, {}, {}, 0, 0, {}, {}, {}, {}, std::move(name)});
        scene.initial_docking.push_back({id, station, port});
    };
    berth(interceptor, lr5_cargo_ship, solar_system_id, lr5_solar_station, 2);
    berth(medium, lr5_scout_ship, solar_system_id, lr5_solar_station, 7);
    berth(heavy, lr5_heavy_ship, solar_system_id, lr5_solar_station, 9);
    berth(medium, lr5_trappist_ship, trappist_system_id, lr5_trappist_station, 4, "TRAPPIST RESEARCH CRUISER");
    berth(heavy, lr5_andromeda_ship, andromeda_system_id, lr5_andromeda_station, 6, "ANDROMEDA GUARD BATTLESHIP");
}

} // namespace

sim::PrototypeId civilian_design(const sim::Simulation& world, CivilianModelRole role) {
    for (const auto& model : world.models().matching<CivilianModelRole>()) {
        if (*world.models().try_get<CivilianModelRole>(model) == role) return model;
    }
    throw std::invalid_argument("missing civilian design");
}

sim::ModelPlacement circular_placement(const sim::Simulation& world, sim::PrototypeId model,
    std::uint32_t system_id, double radius, double phase) {
    const auto* system = world.find_star_system(system_id);
    if (!system || system->celestial_bodies.size() != 1 || !std::isfinite(radius)
        || !std::isfinite(phase) || radius > 1e13) throw std::invalid_argument("invalid circular orbit");
    const auto& star = system->celestial_bodies.front();
    if (star.type != sim::CelestialBodyType::Star || star.parent_body_id || star.mass <= 0 ||
        !std::isfinite(star.mass) || !std::isfinite(star.radius) || star.radius <= 0 ||
        !(radius > star.radius + 100)) throw std::invalid_argument("orbit requires a fixed central star");
    const sim::Vec2 radial{std::cos(phase), std::sin(phase)};
    const auto velocity = perpendicular(radial) * std::sqrt(sim::constants::gravitational_constant * star.mass / radius);
    return {model, 0, system_id, radial * radius, velocity, 0, 0, {}};
}

sim::WorldDefinition make_lr5() {
    Lr5Builder builder;
    builder.initialize_universe();
    builder.initialize_stations();
    builder.initialize_spacecrafts();
    auto world = std::move(builder.scene);
    world.universe = std::move(builder.universe_state);
    world.active_ship = lr5_cargo_ship;
    world.catalog = std::move(builder.catalog);
    world.circular_pair = sim::CircularPairDefinition{builder.solar_system_id, builder.saturn_body_id,
        builder.pan_body_id, scenarios::lr5_parameters::pan_orbital_radius, 0.0, "Сатурн", "Пан"};
    world.initial_orbit_stations = {lr5_solar_station, lr5_trappist_station, lr5_andromeda_station};
    world.initial_field_stations = world.initial_orbit_stations;
    return world;
}

void reset_lr5_strategy_demo(sim::Simulation& world, std::uint32_t seed) {
    world.reset(make_lr5(), seed);
}

namespace {

void assign_beacon_start(sim::WorldDefinition& profile, std::uint32_t ship_id, std::uint32_t beacon) {
    auto ship = std::ranges::find(profile.models, ship_id, &sim::ModelPlacement::id);
    if (ship == profile.models.end()) throw std::logic_error("LR-5 required ship missing");
    std::erase_if(profile.initial_docking, [ship_id](const sim::InitialDockingPlacement& placement) {
        return placement.ship == ship_id;
    });
    profile.beacon_placements.push_back({ship_id, beacon});
}

} // namespace

void reset_lr5_at_beacon(sim::Simulation& simulation, std::uint32_t seed, std::uint32_t beacon,
    bool clear_asteroids) {
    auto profile = make_lr5();
    assign_beacon_start(profile, profile.active_ship, beacon);
    // Порядок выдачи ID/RNG сохраняется и при демонстрационном выключении помех.
    profile.keep_starting_asteroids = !clear_asteroids;
    simulation.reset(std::move(profile), seed);
}

void reset_lr5_civilian_session(sim::Simulation& simulation, std::uint32_t seed) {
    auto profile = make_lr5();
    assign_beacon_start(profile, lr5_cargo_ship, lr5_earth_beacon);
    assign_beacon_start(profile, lr5_scout_ship, lr5_mars_beacon);
    simulation.reset(std::move(profile), seed);
}

std::unique_ptr<sim::AgentSimulation> make_lr5_civilian_controller(sim::Simulation& world) {
    reset_lr5_civilian_session(world, world.seed());
    const auto* pickup = world.find_beacon(lr5_earth_beacon);
    const auto* survey = world.find_beacon(lr5_mars_beacon);
    const auto* delivery = world.find_beacon(lr5_saturn_beacon);
    if (!pickup || !survey || !delivery ||
        !world.find_spacecraft(lr5_scout_ship)) return {};
    auto session = std::make_unique<sim::AgentSimulation>(world);
    sim::CivilianTask cargo_task{}, scout_task{};
    cargo_task.id = 1;
    cargo_task.role = agents::Role::Cargo;
    cargo_task.pickup = pickup->id;
    cargo_task.objectives = {delivery->id};
    scout_task.id = 2;
    scout_task.role = agents::Role::Scout;
    scout_task.pickup = survey->id;
    scout_task.objectives = {delivery->id, survey->id};
    scout_task.use_a_star = true;
    if (!session->assign(lr5_cargo_ship, std::move(cargo_task), pickup->id)
        || !session->assign(lr5_scout_ship, std::move(scout_task), survey->id)) return {};
    for (const auto& station : world.stations()) {
        const auto* system = world.find_star_system(station.current_system_id);
        if (!system || system->navigation_beacons.empty()) continue;
        const auto waypoint = std::ranges::min_element(system->navigation_beacons, {}, [&](const auto& beacon) {
            return (beacon.body.position - station.body.position).length();
        });
        session->add_service({station.id, waypoint->id, 1000, 100});
    }
    return session;
}

} // namespace scenarios
