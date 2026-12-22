#include "scenarios/lr5_parameters.hpp"
#include "scenarios/lr5.hpp"

#include "sim/physics/constants.hpp"
#include "sim/world/orbital_motion.hpp"

#include <algorithm>
#include <cmath>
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
    std::vector<OrbitalStation> station_list;
    std::vector<Spacecraft> spacecraft_list;
    Spacecraft medium_design;
    Spacecraft heavy_design;
    std::uint32_t next_entity_id = 1;
    std::uint32_t active_spacecraft_id{};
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
    OrbitalStation create_station(StationModel, std::uint32_t, std::uint32_t, const Orbit&);
    void initialize_spacecrafts();
    void initialize_interceptor();
    void initialize_medium_cruiser();
    void initialize_heavy_battleship();
    void initialize_trappist_cruiser();
    void initialize_andromeda_battleship();

    std::uint32_t next_id() { return next_entity_id++; }
    OrbitalStation* station_for(std::uint32_t id) {
        const auto station = std::ranges::find(station_list, id, &OrbitalStation::id);
        return station == station_list.end() ? nullptr : &*station;
    }
    OrbitalStation& solar_station() {
        auto* station = station_for(lr5_solar_station);
        if (!station) throw std::logic_error("LR-5 solar station role not linked");
        return *station;
    }
};

DockingPort& require_port(OrbitalStation& station, std::size_t id) {
    auto port = std::ranges::find(station.ports, id, &DockingPort::id);
    if (port == station.ports.end()) throw std::logic_error("LR-5 port role not linked");
    return *port;
}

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

    const auto add_body = [&](const std::string& name,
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
    };

    const std::uint32_t sun_body_id = add_body(
        "Sun",
        CelestialBodyType::Star,
        {},
        scenarios::lr5_parameters::solar_mass,
        scenarios::lr5_parameters::solar_radius,
        {},
        {255, 216, 120}
    );
    const std::uint32_t mercury = add_body("Mercury", CelestialBodyType::Planet, sun_body_id,
        3.3011e23, 2.4397e6, make_orbit(57.909e9, 0.2056, 0.1), {170, 160, 145});
    const std::uint32_t venus = add_body("Venus", CelestialBodyType::Planet, sun_body_id,
        4.8675e24, 6.0518e6, make_orbit(108.21e9, 0.0068, 1.2), {220, 185, 120});
    const std::uint32_t earth = add_body("Earth", CelestialBodyType::Planet, sun_body_id,
        5.97237e24, 6.371e6, make_orbit(149.598e9, 0.0167, 2.0), {95, 150, 255});
    add_body("Moon", CelestialBodyType::Satellite, earth,
        7.342e22, 1.7374e6, make_orbit(384.4e6, 0.0549, 0.4), {190, 190, 185});
    const std::uint32_t mars = add_body("Mars", CelestialBodyType::Planet, sun_body_id,
        6.4171e23, 3.3895e6, make_orbit(227.956e9, 0.0934, 2.8), {210, 100, 70});
    add_body("Phobos", CelestialBodyType::Satellite, mars,
        1.0659e16, 11.1e3, make_orbit(9.376e6, 0.0151, 0.2), {150, 135, 120});
    add_body("Deimos", CelestialBodyType::Satellite, mars,
        1.4762e15, 6.2e3, make_orbit(23.463e6, 0.00033, 1.8), {155, 140, 125});
    const std::uint32_t jupiter = add_body("Jupiter", CelestialBodyType::Planet, sun_body_id,
        1.898e27, 69.911e6, make_orbit(778.479e9, 0.0489, 3.3), {215, 170, 125});
    add_body("Io", CelestialBodyType::Satellite, jupiter,
        8.93e22, 1.821e6, make_orbit(421.7e6, 0.0041, 0.8), {230, 205, 95});
    add_body("Europa", CelestialBodyType::Satellite, jupiter,
        4.8e22, 1.5608e6, make_orbit(671.1e6, 0.009, 1.7), {190, 195, 205});
    add_body("Ganymede", CelestialBodyType::Satellite, jupiter,
        1.4819e23, 2.634e6, make_orbit(1.0704e9, 0.0013, 2.6), {175, 160, 140});
    add_body("Callisto", CelestialBodyType::Satellite, jupiter,
        1.0759e23, 2.410e6, make_orbit(1.8827e9, 0.0074, 3.1), {135, 125, 115});
    saturn_body_id = add_body("Saturn", CelestialBodyType::Planet, sun_body_id,
        scenarios::lr5_parameters::saturn_mass, scenarios::lr5_parameters::saturn_mean_radius,
        make_orbit(1.4335e12, 0.0565, 4.2), {220, 190, 130});
    pan_body_id = add_body("Pan", CelestialBodyType::Satellite, saturn_body_id,
        scenarios::lr5_parameters::pan_mass, scenarios::lr5_parameters::pan_mean_radius,
        make_orbit(scenarios::lr5_parameters::pan_orbital_radius, 0.0, 0.0), {180, 165, 130});
    add_body("Titan", CelestialBodyType::Satellite, saturn_body_id,
        1.3452e23, 2.5747e6, make_orbit(1.22187e9, 0.0288, 2.2), {205, 155, 90});
    add_body("Enceladus", CelestialBodyType::Satellite, saturn_body_id,
        1.08e20, 252.1e3, make_orbit(237.948e6, 0.0047, 1.3), {210, 230, 245});
    const std::uint32_t uranus = add_body("Uranus", CelestialBodyType::Planet, sun_body_id,
        8.681e25, 25.362e6, make_orbit(2.870972e12, 0.0463, 5.0), {120, 215, 225});
    add_body("Titania", CelestialBodyType::Satellite, uranus,
        3.527e21, 788.9e3, make_orbit(435.91e6, 0.0011, 0.5), {170, 170, 165});
    add_body("Oberon", CelestialBodyType::Satellite, uranus,
        3.014e21, 761.4e3, make_orbit(583.52e6, 0.0014, 2.1), {150, 145, 140});
    const std::uint32_t neptune = add_body("Neptune", CelestialBodyType::Planet, sun_body_id,
        1.024e26, 24.622e6, make_orbit(4.5e12, 0.0086, 5.7), {75, 120, 235});
    add_body("Triton", CelestialBodyType::Satellite, neptune,
        2.14e22, 1.353e6, make_orbit(354.759e6, 0.000016, 1.1), {185, 205, 225});
    add_body("Asteroid Belt", CelestialBodyType::AsteroidBelt, sun_body_id,
        0.0, 80.0e9, make_orbit(414.0e9, 0.10, 0.0), {165, 135, 95});

    const auto add_beacon = [&](const std::string& name,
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
    };

    add_beacon("Mercury: beacon 1", mercury, 80.0e6, 0.0, 60.0e6, 15.0e6);
    add_beacon("Venus: beacon 1", venus, 160.0e6, 0.4, 100.0e6, 25.0e6);
    add_beacon("Earth: beacon 1", earth, 180.0e6, 0.8, 120.0e6, 30.0e6);
    add_beacon("Mars: beacon 1", mars, 140.0e6, 1.2, 100.0e6, 25.0e6);
    add_beacon("Jupiter: beacon 1", jupiter, 2.6e9, 1.6, 900.0e6, 120.0e6);
    add_beacon(
        "Saturn: beacon 1",
        saturn_body_id,
        scenarios::lr5_parameters::pan_orbital_radius + 40'000.0,
        206'000.0 / scenarios::lr5_parameters::pan_orbital_radius,
        120'000.0,
        10'000.0
    );
    add_beacon("Uranus: beacon 1", uranus, 900.0e6, 2.4, 350.0e6, 80.0e6);
    add_beacon("Neptune: beacon 1", neptune, 700.0e6, 2.8, 300.0e6, 70.0e6);
    add_beacon(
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

    const auto add_body = [&](const std::string& name,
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

    const std::uint32_t star = add_body(
        "TRAPPIST-1",
        CelestialBodyType::Star,
        {},
        0.0898 * scenarios::lr5_parameters::solar_mass,
        0.1192 * scenarios::lr5_parameters::solar_radius,
        {},
        {255, 95, 65}
    );

    const std::uint32_t trappist_b = add_body(
        "TRAPPIST-1 b",
        CelestialBodyType::Planet,
        star,
        earth_masses(1.374),
        earth_radii(1.116),
        make_orbit(astronomical_units(0.01154), 0.006, 0.15, 0.05),
        {190, 120, 85}
    );
    const std::uint32_t trappist_c = add_body(
        "TRAPPIST-1 c",
        CelestialBodyType::Planet,
        star,
        earth_masses(1.308),
        earth_radii(1.097),
        make_orbit(astronomical_units(0.01580), 0.007, 1.05, 0.12),
        {155, 125, 105}
    );
    const std::uint32_t trappist_d = add_body(
        "TRAPPIST-1 d",
        CelestialBodyType::Planet,
        star,
        earth_masses(0.388),
        earth_radii(0.788),
        make_orbit(astronomical_units(0.02227), 0.008, 2.10, 0.20),
        {150, 145, 135}
    );
    const std::uint32_t trappist_e = add_body(
        "TRAPPIST-1 e",
        CelestialBodyType::Planet,
        star,
        earth_masses(0.692),
        earth_radii(0.920),
        make_orbit(astronomical_units(0.02925), 0.005, 3.05, 0.28),
        {120, 150, 170}
    );
    const std::uint32_t trappist_f = add_body(
        "TRAPPIST-1 f",
        CelestialBodyType::Planet,
        star,
        earth_masses(1.039),
        earth_radii(1.045),
        make_orbit(astronomical_units(0.03849), 0.010, 4.00, 0.36),
        {145, 155, 165}
    );
    const std::uint32_t trappist_g = add_body(
        "TRAPPIST-1 g",
        CelestialBodyType::Planet,
        star,
        earth_masses(1.321),
        earth_radii(1.129),
        make_orbit(astronomical_units(0.04683), 0.002, 4.85, 0.44),
        {125, 155, 180}
    );
    const std::uint32_t trappist_h = add_body(
        "TRAPPIST-1 h",
        CelestialBodyType::Planet,
        star,
        earth_masses(0.326),
        earth_radii(0.755),
        make_orbit(astronomical_units(0.06189), 0.006, 5.55, 0.52),
        {95, 110, 130}
    );

    const auto add_beacon = [&](const std::string& name,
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
    };

    add_beacon(
        "TRAPPIST-1: interstellar beacon 1",
        star,
        astronomical_units(0.09),
        0.2,
        30'000'000.0,
        8'000'000.0,
        NavigationBeaconType::Interstellar
    );

    add_beacon("TRAPPIST-1 b: beacon 1", trappist_b, earth_radii(1.116) * 8.0,
        0.4, 5'000'000.0, 2'000'000.0);
    add_beacon("TRAPPIST-1 c: beacon 1", trappist_c, earth_radii(1.097) * 9.0,
        0.9, 5'500'000.0, 2'200'000.0);
    add_beacon("TRAPPIST-1 d: beacon 1", trappist_d, earth_radii(0.788) * 10.0,
        1.4, 6'000'000.0, 2'400'000.0);
    add_beacon("TRAPPIST-1 e: beacon 1", trappist_e, earth_radii(0.920) * 12.0,
        1.9, 8'000'000.0, 3'000'000.0);
    add_beacon("TRAPPIST-1 f: beacon 1", trappist_f, earth_radii(1.045) * 14.0,
        2.4, 9'000'000.0, 3'500'000.0);
    add_beacon("TRAPPIST-1 g: beacon 1", trappist_g, earth_radii(1.129) * 16.0,
        2.9, 10'000'000.0, 4'000'000.0);
    add_beacon("TRAPPIST-1 h: beacon 1", trappist_h, earth_radii(0.755) * 20.0,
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

    const auto add_body = [&](const std::string& name,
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
    };

    const auto astronomical_units = [](double value) {
        return value * constants::astronomical_unit;
    };

    const std::uint32_t star = add_body(
        "Andromeda Gateway",
        CelestialBodyType::Star,
        {},
        1.12 * scenarios::lr5_parameters::solar_mass,
        1.25 * scenarios::lr5_parameters::solar_radius,
        {},
        {180, 210, 255}
    );
    const std::uint32_t inner = add_body(
        "Andromeda Gateway b",
        CelestialBodyType::Planet,
        star,
        0.8 * scenarios::lr5_parameters::earth_mass,
        0.9 * scenarios::lr5_parameters::earth_radius,
        make_orbit(astronomical_units(0.62), 0.04, 0.5),
        {150, 145, 135}
    );
    const std::uint32_t middle = add_body(
        "Andromeda Gateway c",
        CelestialBodyType::Planet,
        star,
        2.1 * scenarios::lr5_parameters::earth_mass,
        1.35 * scenarios::lr5_parameters::earth_radius,
        make_orbit(astronomical_units(1.35), 0.08, 2.1),
        {110, 160, 205}
    );
    const std::uint32_t outer = add_body(
        "Andromeda Gateway d",
        CelestialBodyType::Planet,
        star,
        8.0 * scenarios::lr5_parameters::earth_mass,
        3.0 * scenarios::lr5_parameters::earth_radius,
        make_orbit(astronomical_units(3.7), 0.12, 4.3),
        {115, 120, 190}
    );

    const auto add_beacon = [&](const std::string& name,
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
    };

    add_beacon(
        "Andromeda Gateway: interstellar beacon 1",
        star,
        astronomical_units(6.0),
        0.35,
        1.0e9,
        140.0e6,
        NavigationBeaconType::Interstellar
    );
    add_beacon("Andromeda Gateway b: beacon 1", inner, 160.0e6, 0.6, 120.0e6, 30.0e6);
    add_beacon("Andromeda Gateway c: beacon 1", middle, 240.0e6, 1.3, 160.0e6, 40.0e6);
    add_beacon("Andromeda Gateway d: beacon 1", outer, 900.0e6, 2.4, 350.0e6, 80.0e6);

    galaxy.star_systems.push_back(system);
}

void Lr5Builder::initialize_navigation_graph(Universe& universe) {
    RouteGraph& graph = universe.navigation_network.route_graph;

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
            forward.gate_id = next_id();
        } else {
            forward.travel_use.energy_j = estimated_time * 1.0e6;
        }


        RouteEdge backward = forward;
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


OrbitalStation Lr5Builder::create_station(
    StationModel station_class,
    std::uint32_t system_id,
    std::uint32_t parent_body_id,
    const Orbit& orbit
) {
    OrbitalStation station;
    station.id = station_identity(station_class);
    station.current_system_id = system_id;
    station.orbit_parent_body_id = parent_body_id;
    station.target_orbit = orbit;
    station.stationkeeping_enabled = true;

    if (station_class == StationModel::SaturnComplex) {
        station.name = "Saturn Orbital Complex";
        station.width = 1'400.0;
        station.height = 800.0;
        station.dry_mass = 12.0e9;
        station.stationkeeping_fuel_mass = 1.0e9;
        station.shield_radius = 1'800.0;
        station.colliders = {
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
        station.ports = {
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
        station.name = "TRAPPIST-1 E Research Complex";
        station.width = 1'000.0;
        station.height = 600.0;
        station.dry_mass = 6.0e9;
        station.stationkeeping_fuel_mass = 0.6e9;
        station.shield_radius = 1'400.0;
        station.colliders = {
            {{-260.0, 0.0}, 170.0}, {{0.0, 0.0}, 210.0},
            {{250.0, 0.0}, 165.0}, {{0.0, 220.0}, 95.0},
            {{0.0, -220.0}, 95.0}
        };
        station.ports = {
            {0, "S-1", DockClass::Small, {-480.0, 160.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {1, "S-2", DockClass::Small, {-480.0, -160.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {2, "S-3", DockClass::Small, {0.0, 290.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
            {3, "S-4", DockClass::Small, {0.0, -290.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
            {4, "M-1", DockClass::Medium, {490.0, 0.0}, {1.0, 0.0}, 250.0, 60.0, 300.0, {}},
            {5, "M-2", DockClass::Medium, {-490.0, 0.0}, {-1.0, 0.0}, 250.0, 60.0, 300.0, {}}
        };
    } else {
        station.name = "Andromeda Gateway Bastion";
        station.width = 2'000.0;
        station.height = 1'100.0;
        station.dry_mass = 30.0e9;
        station.stationkeeping_fuel_mass = 3.0e9;
        station.shield_radius = 2'800.0;
        station.colliders = {
            {{-600.0, 0.0}, 320.0}, {{-250.0, 0.0}, 390.0},
            {{170.0, 0.0}, 410.0}, {{590.0, 0.0}, 300.0},
            {{-150.0, 420.0}, 150.0}, {{-150.0, -420.0}, 150.0}
        };
        station.ports = {
            {0, "S-1", DockClass::Small, {-950.0, 300.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {1, "S-2", DockClass::Small, {-950.0, -300.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {2, "S-3", DockClass::Small, {-150.0, 540.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
            {3, "S-4", DockClass::Small, {-150.0, -540.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
            {4, "M-1", DockClass::Medium, {350.0, 540.0}, {0.0, 1.0}, 250.0, 60.0, 300.0, {}},
            {5, "M-2", DockClass::Medium, {350.0, -540.0}, {0.0, -1.0}, 250.0, 60.0, 300.0, {}},
            {6, "H-1", DockClass::Heavy, {990.0, 0.0}, {1.0, 0.0}, 1'000.0, 180.0, 900.0, {}}
        };
    }

    return station;
}

// Создает станции всех локальных систем
void Lr5Builder::initialize_stations() {
    station_list.clear();
    // Роли сохраняют номера независимо от порядка деклараций станций.
    for (auto expected : {lr5_solar_station, lr5_trappist_station, lr5_andromeda_station}) {
        if (next_id() != expected) {
            throw std::logic_error("LR-5 fixed station identities conflict with the catalog");
        }
    }


    Orbit saturn_orbit;
    saturn_orbit.semi_major_axis = scenarios::lr5_parameters::pan_orbital_radius;
    saturn_orbit.initial_true_anomaly = 206'000.0 / scenarios::lr5_parameters::pan_orbital_radius;
    station_list.push_back(create_station(
        StationModel::SaturnComplex,
        solar_system_id,
        saturn_body_id,
        saturn_orbit
    ));

    Orbit trappist_orbit;
    trappist_orbit.semi_major_axis = 40.0e6;
    trappist_orbit.eccentricity = 0.002;
    trappist_orbit.initial_true_anomaly = 0.8;
    station_list.push_back(create_station(
        StationModel::TrappistResearch,
        trappist_system_id,
        trappist_station_body,
        trappist_orbit
    ));

    Orbit andromeda_orbit;
    andromeda_orbit.semi_major_axis = 120.0e6;
    andromeda_orbit.eccentricity = 0.005;
    andromeda_orbit.initial_true_anomaly = 2.1;
    station_list.push_back(create_station(
        StationModel::AndromedaBastion,
        andromeda_system_id,
        andromeda_station_body,
        andromeda_orbit
    ));
}

// Создает начальные корабли
void Lr5Builder::initialize_spacecrafts() {
    // Создаем корабли в порядке их начальных доков
    initialize_interceptor();
    initialize_medium_cruiser();
    initialize_heavy_battleship();
    initialize_trappist_cruiser();
    initialize_andromeda_battleship();


}

// Создает перехватчик
void Lr5Builder::initialize_interceptor() {
    Spacecraft ship;

    // Задаем корпус, двигатели и начальный док
    ship.id = next_id();
    ship.current_system_id = solar_system_id;
    ship.name = "INTERCEPTOR";
    ship.bounding_radius = 16.0;
    ship.colliders = {{{-5.0, 0.0}, 9.0}, {{7.0, 0.0}, 7.0}};
    ship.homing_missile = {
        400.0, 210.0, 30'000.0, 300.0, 2.0, 10'000.0,
        constants::pi, 30.0, false
    };
    ship.engines = lr5_interceptor_engines();
    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();

    // Привязываем перехватчик к малому порту S-3 по ID
    DockingPort& port = require_port(solar_station(), 2);
    ship.docking = DockingReference{solar_station().id, port.id};

    spacecraft_list.push_back(ship);
    active_spacecraft_id = ship.id;
    port.occupied_ship = ship.id;
}

// Создает средний крейсер
void Lr5Builder::initialize_medium_cruiser() {
    Spacecraft ship;

    // Настраиваем массу, вооружение и коллайдеры крейсера
    ship.id = next_id();
    ship.current_system_id = solar_system_id;
    ship.spacecraft_class = SpacecraftClass::MediumCruiser;
    ship.name = "MEDIUM CRUISER";
    ship.length = 250.0;
    ship.width = 100.0;
    ship.dry_mass = 12.0e6;
    ship.fuel_mass = 8.0e6;
    ship.maximum_fuel_mass = 8.0e6;
    ship.standard_ammo = 40;
    ship.homing_ammo = 24;
    ship.railgun_ammo = 300;
    ship.hit_points = 1'000.0;
    ship.maximum_hit_points = 1'000.0;
    ship.impact_energy_per_hit_point = 100.0e6;
    ship.bounding_radius = 130.0;
    ship.radar_range = 25'000.0;
    ship.target_acquisition_range = 15'000.0;
    ship.homing_missile = {
        400.0, 210.0, 30'000.0, 300.0, 2.0, 25'000.0,
        constants::pi, 30.0, false
    };
    ship.colliders = {
        {{-75.0, 0.0}, 48.0},
        {{10.0, 0.0}, 46.0},
        {{85.0, 0.0}, 30.0}
    };
    ship.engines = {
        {"Main upper", EngineRole::Main, {-97.0, 9.5}, 6.0e6, 480.0},
        {"Main lower", EngineRole::Main, {-97.0, -8.5}, 6.0e6, 480.0},
        {"Left upper", EngineRole::Left, {-97.0, 40.5}, 2.0e6, 480.0},
        {"Left lower", EngineRole::Left, {-97.0, 27.5}, 2.0e6, 480.0},
        {"Right upper", EngineRole::Right, {-97.0, -27.0}, 2.0e6, 480.0},
        {"Right lower", EngineRole::Right, {-97.0, -40.0}, 2.0e6, 480.0}
    };
    ship.turrets = {{{-10.0, 21.0}}, {{-10.0, -21.0}}};
    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();

    medium_design = ship;
    // Привязываем крейсер к среднему порту M-2 по ID
    DockingPort& port = require_port(solar_station(), 7);
    ship.docking = DockingReference{solar_station().id, port.id};

    spacecraft_list.push_back(ship);
    port.occupied_ship = ship.id;
}

// Создает тяжелый линкор
void Lr5Builder::initialize_heavy_battleship() {
    Spacecraft ship;

    // Настраиваем тяжелый линкор и его вооружение
    ship.id = next_id();
    ship.current_system_id = solar_system_id;
    ship.spacecraft_class = SpacecraftClass::HeavyBattleship;
    ship.name = "HEAVY BATTLESHIP";
    ship.length = 800.0;
    ship.width = 320.0;
    ship.dry_mass = 2.2e9;
    ship.fuel_mass = 1.1e9;
    ship.maximum_fuel_mass = 1.1e9;
    ship.standard_ammo = 80;
    ship.homing_ammo = 48;
    ship.railgun_ammo = 1'200;
    ship.hit_points = 5'000.0;
    ship.maximum_hit_points = 5'000.0;
    ship.impact_energy_per_hit_point = 5.0e9;
    ship.bounding_radius = 430.0;
    ship.radar_range = 60'000.0;
    ship.target_acquisition_range = 40'000.0;
    ship.standard_missile = {
        20'000.0, 12'000.0, 4.0e6, 450.0, 4.0, 0.0,
        45.0 * constants::pi / 180.0, 90.0, true
    };
    ship.homing_missile = {
        35'000.0, 23'000.0, 7.0e6, 480.0, 6.0, 60'000.0,
        45.0 * constants::pi / 180.0, 120.0, true
    };
    ship.railgun = {5'000.0, 6'000.0, 2.5, 20.0, 1.0};
    ship.colliders = {
        {{-260.0, 0.0}, 145.0},
        {{-60.0, 0.0}, 155.0},
        {{155.0, 0.0}, 125.0},
        {{315.0, 0.0}, 72.0}
    };
    ship.engines = {
        {"Main center", EngineRole::Main, {-355.0, 0.0}, 300.0e6, 650.0,
         0.0, 5.0 * constants::pi / 180.0, false, 0.0, true, false, 0.20},
        {"Main upper", EngineRole::Main, {-350.0, 40.0}, 300.0e6, 650.0,
         0.0, 0.0, false, 0.0, true, false, 0.20},
        {"Main lower", EngineRole::Main, {-350.0, -40.0}, 300.0e6, 650.0,
         0.0, 0.0, false, 0.0, true, false, 0.20},
        {"Auxiliary left", EngineRole::Left, {-355.0, 95.0}, 100.0e6, 650.0,
         0.0, 0.0, false, 0.0, true, false, 0.20},
        {"Auxiliary right", EngineRole::Right, {-355.0, -95.0}, 100.0e6, 650.0,
         0.0, 0.0, false, 0.0, true, false, 0.20}
    };
    ship.turrets = {
        {{-80.0, 108.0}},
        {{-80.0, -108.0}},
        {{120.0, 82.0}},
        {{120.0, -82.0}}
    };
    ship.body.mass = ship.total_mass();
    ship.body.inertia = ship.moment_of_inertia();

    heavy_design = ship;
    // Привязываем линкор к тяжелому порту H-1 по ID
    DockingPort& port = require_port(solar_station(), 9);
    ship.docking = DockingReference{solar_station().id, port.id};

    spacecraft_list.push_back(ship);
    port.occupied_ship = ship.id;
}

// Добавляет исследовательский крейсер TRAPPIST-1
void Lr5Builder::initialize_trappist_cruiser() {
    auto* station = station_for(lr5_trappist_station);
    if (!station) throw std::logic_error("LR-5 station role not linked");
    Spacecraft ship = medium_design;
    ship.id = next_id();
    ship.name = "TRAPPIST RESEARCH CRUISER";
    ship.current_system_id = station->current_system_id;
    ship.selected_target.reset();
    ship.warp_drive = {};

    // Привязываем крейсер к среднему порту M-1 по ID
    DockingPort& port = require_port(*station, 4);
    ship.docking = DockingReference{station->id, port.id};
    ship.docking_assist.reset();
    port.occupied_ship = ship.id;
    spacecraft_list.push_back(ship);
}

// Добавляет линкор охраны Andromeda Gateway
void Lr5Builder::initialize_andromeda_battleship() {
    auto* station = station_for(lr5_andromeda_station);
    if (!station) throw std::logic_error("LR-5 station role not linked");
    Spacecraft ship = heavy_design;
    ship.id = next_id();
    ship.name = "ANDROMEDA GUARD BATTLESHIP";
    ship.current_system_id = station->current_system_id;
    ship.selected_target.reset();
    ship.warp_drive = {};

    // Привязываем линкор к тяжелому порту H-1 по ID
    DockingPort& port = require_port(*station, 6);
    ship.docking = DockingReference{station->id, port.id};
    ship.docking_assist.reset();
    port.occupied_ship = ship.id;
    spacecraft_list.push_back(ship);
}


} // namespace

std::vector<sim::Engine> lr5_interceptor_engines() {
    using sim::EngineRole;
    namespace constants = sim::constants;
    return {
        {"Central", EngineRole::Main, {-11.4, 0.0}, 700'000.0, 450.0, 0.0, 15.0 * constants::pi / 180.0},
        {"Left", EngineRole::Left, {-11.2, 4.5}, 160'000.0, 450.0},
        {"Right", EngineRole::Right, {-11.2, -4.5}, 160'000.0, 450.0}
    };
}

void reset_lr5_strategy_demo(sim::Simulation& world, std::uint32_t seed) {
    auto profile = make_lr5();
    auto scout = std::ranges::find(profile.spacecraft, lr5_scout_ship, &sim::Spacecraft::id);
    if (scout == profile.spacecraft.end()) {
        throw std::logic_error("LR-5 strategy scout role is missing");
    }
    scout->cargo_capacity_lots = 1;
    world.reset(std::move(profile), seed);
}

sim::WorldDefinition make_lr5() {
    Lr5Builder builder;
    builder.initialize_universe();
    builder.initialize_stations();
    builder.initialize_spacecrafts();
    sim::WorldDefinition world;
    world.universe = std::move(builder.universe_state);
    world.stations = std::move(builder.station_list);
    world.spacecraft = std::move(builder.spacecraft_list);
    world.active_ship = builder.active_spacecraft_id;
    for (auto& ship : world.spacecraft) {
        if (!ship.docking) continue;
        world.initial_docking.push_back({ship.id, ship.docking->station_id, ship.docking->port_id});
        ship.docking.reset();
    }
    for (auto& station : world.stations) {
        for (auto& port : station.ports) port.occupied_ship.reset();
    }
    world.circular_pair = sim::CircularPairDefinition{builder.solar_system_id, builder.saturn_body_id,
        builder.pan_body_id, scenarios::lr5_parameters::pan_orbital_radius, 0.0, "Сатурн", "Пан"};
    world.initial_orbit_stations = {lr5_solar_station, lr5_trappist_station, lr5_andromeda_station};
    world.initial_field_stations = world.initial_orbit_stations;
    return world;
}

namespace {

void assign_beacon_start(sim::WorldDefinition& profile, std::uint32_t ship_id, std::uint32_t beacon) {
    auto ship = std::ranges::find(profile.spacecraft, ship_id, &sim::Spacecraft::id);
    if (ship == profile.spacecraft.end()) throw std::logic_error("LR-5 required ship missing");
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

} // namespace scenarios
