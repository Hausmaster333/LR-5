#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sim {

namespace {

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

double warp_preparation_for(const Spacecraft& ship, const Route& route) {
    const double class_factor = ship.spacecraft_class == SpacecraftClass::Interceptor ? 1.0
        : ship.spacecraft_class == SpacecraftClass::MediumCruiser ? 1.7
        : 2.6;
    const double route_factor = std::max(1.0, route.total_estimated_time / 20.0);

    return 5.0 * class_factor * std::sqrt(route_factor);
}

} // namespace

const StarSystem& Simulation::solar_system() const {
    const Galaxy* galaxy = active_galaxy();

    if (galaxy) {
        const auto iterator = std::find_if(
            galaxy->star_systems.begin(),
            galaxy->star_systems.end(),
            [](const StarSystem& system) {
                return system.name == "Solar System";
            }
        );

        if (iterator != galaxy->star_systems.end()) {
            return *iterator;
        }
    }

    return universe_state.galaxies.front().star_systems.front();
}

const StarSystem& Simulation::active_star_system() const {
    if (const StarSystem* system = find_star_system(active_star_system_id)) {
        return *system;
    }

    return solar_system();
}

const RouteGraph& Simulation::route_graph() const {
    return universe_state.navigation_network.route_graph;
}

const Route* Simulation::active_route() const {
    return has_current_route ? &current_route : nullptr;
}

const StarSystem* Simulation::find_star_system(std::uint32_t system_id) const {
    for (const Galaxy& galaxy : universe_state.galaxies) {
        const auto iterator = std::find_if(
            galaxy.star_systems.begin(),
            galaxy.star_systems.end(),
            [system_id](const StarSystem& system) {
                return system.id == system_id;
            }
        );

        if (iterator != galaxy.star_systems.end()) {
            return &*iterator;
        }
    }

    return nullptr;
}

const StarSystem* Simulation::find_star_system_for_beacon(
    std::uint32_t beacon_id
) const {
    for (const Galaxy& galaxy : universe_state.galaxies) {
        for (const StarSystem& system : galaxy.star_systems) {
            if (find_navigation_beacon(system, beacon_id)) {
                return &system;
            }
        }
    }

    return nullptr;
}

const Galaxy* Simulation::find_galaxy_for_system(std::uint32_t system_id) const {
    for (const Galaxy& galaxy : universe_state.galaxies) {
        const auto iterator = std::find_if(
            galaxy.star_systems.begin(),
            galaxy.star_systems.end(),
            [system_id](const StarSystem& system) {
                return system.id == system_id;
            }
        );

        if (iterator != galaxy.star_systems.end()) {
            return &galaxy;
        }
    }

    return nullptr;
}

const Galaxy* Simulation::find_galaxy_for_beacon(std::uint32_t beacon_id) const {
    if (const StarSystem* system = find_star_system_for_beacon(beacon_id)) {
        return find_galaxy_for_system(system->id);
    }

    return nullptr;
}

const Galaxy* Simulation::active_galaxy() const {
    if (const Galaxy* galaxy = find_galaxy_for_system(active_star_system_id)) {
        return galaxy;
    }

    return universe_state.galaxies.empty() ? nullptr : &universe_state.galaxies.front();
}

Galaxy* Simulation::active_galaxy() {
    for (Galaxy& galaxy : universe_state.galaxies) {
        const auto iterator = std::find_if(
            galaxy.star_systems.begin(),
            galaxy.star_systems.end(),
            [&](const StarSystem& system) {
                return system.id == active_star_system_id;
            }
        );

        if (iterator != galaxy.star_systems.end()) {
            return &galaxy;
        }
    }

    return universe_state.galaxies.empty() ? nullptr : &universe_state.galaxies.front();
}

const NavigationBeacon* Simulation::find_beacon(std::uint32_t beacon_id) const {
    for (const Galaxy& galaxy : universe_state.galaxies) {
        for (const StarSystem& system : galaxy.star_systems) {
            if (const NavigationBeacon* beacon = find_navigation_beacon(system, beacon_id)) {
                return beacon;
            }
        }
    }

    return nullptr;
}

const NavigationBeacon* Simulation::find_nearest_beacon(
    const Vec2& position,
    double radius
) const {
    const StarSystem& system = active_star_system();

    const NavigationBeacon* best = nullptr;
    double best_distance = radius;

    for (const NavigationBeacon& beacon : system.navigation_beacons) {
        const double distance = (beacon.body.position - position).length();

        if (beacon.jump_available && distance <= best_distance) {
            best = &beacon;
            best_distance = distance;
        }
    }

    return best;
}

const RouteNode* Simulation::route_node_for_beacon(std::uint32_t beacon_id) const {
    return universe_state.navigation_network.route_graph.find_node_by_beacon(beacon_id);
}

void Simulation::initialize_universe() {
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

void Simulation::initialize_solar_system(Galaxy& galaxy) {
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

    sun_body_id = add_body(
        "Sun",
        CelestialBodyType::Star,
        {},
        constants::solar_mass,
        constants::solar_radius,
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
        constants::saturn_mass, constants::saturn_mean_radius,
        make_orbit(1.4335e12, 0.0565, 4.2), {220, 190, 130});
    pan_body_id = add_body("Pan", CelestialBodyType::Satellite, saturn_body_id,
        constants::pan_mass, constants::pan_mean_radius,
        make_orbit(constants::pan_orbital_radius, 0.0002, 0.0), {180, 165, 130});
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
                                double safe_exit_radius) {
        NavigationBeacon beacon;
        beacon.id = next_id();
        beacon.name = name;
        beacon.parent_body_id = parent_body_id;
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
    saturn_beacon_id = add_beacon(
        "Saturn: beacon 1",
        saturn_body_id,
        constants::pan_orbital_radius + 40'000.0,
        206'000.0 / constants::pan_orbital_radius,
        120'000.0,
        10'000.0
    );
    add_beacon("Uranus: beacon 1", uranus, 900.0e6, 2.4, 350.0e6, 80.0e6);
    add_beacon("Neptune: beacon 1", neptune, 700.0e6, 2.8, 300.0e6, 70.0e6);
    solar_interstellar_beacon_id = add_beacon(
        "Solar System: interstellar beacon 1",
        sun_body_id,
        50.0 * constants::astronomical_unit,
        0.35,
        800'000'000.0,
        120'000'000.0
    );

    galaxy.star_systems.push_back(system);
}

void Simulation::initialize_trappist_system(Galaxy& galaxy) {
    StarSystem system;
    system.id = next_id();
    system.name = "TRAPPIST-1";
    system.interstellar_position_ly = {40.5, 0.0};
    trappist_system_id = system.id;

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
        return value * constants::earth_mass;
    };
    const auto earth_radii = [](double value) {
        return value * constants::earth_radius;
    };
    const auto astronomical_units = [](double value) {
        return value * constants::astronomical_unit;
    };

    const std::uint32_t star = add_body(
        "TRAPPIST-1",
        CelestialBodyType::Star,
        {},
        0.0898 * constants::solar_mass,
        0.1192 * constants::solar_radius,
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
                                double safe_exit_radius) {
        NavigationBeacon beacon;
        beacon.id = next_id();
        beacon.name = name;
        beacon.parent_body_id = parent_body_id;
        beacon.orbit = make_orbit(orbital_radius, 0.0, phase);
        beacon.activation_radius = activation_radius;
        beacon.safe_exit_radius = safe_exit_radius;
        system.navigation_beacons.push_back(beacon);
        return beacon.id;
    };

    trappist_interstellar_beacon_id = add_beacon(
        "TRAPPIST-1: interstellar beacon 1",
        star,
        astronomical_units(0.09),
        0.2,
        30'000'000.0,
        8'000'000.0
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

void Simulation::initialize_andromeda_system(Galaxy& galaxy) {
    StarSystem system;
    system.id = next_id();
    system.name = "Andromeda Gateway";
    system.interstellar_position_ly = {0.0, 0.0};
    andromeda_system_id = system.id;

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
        1.12 * constants::solar_mass,
        1.25 * constants::solar_radius,
        {},
        {180, 210, 255}
    );
    const std::uint32_t inner = add_body(
        "Andromeda Gateway b",
        CelestialBodyType::Planet,
        star,
        0.8 * constants::earth_mass,
        0.9 * constants::earth_radius,
        make_orbit(astronomical_units(0.62), 0.04, 0.5),
        {150, 145, 135}
    );
    const std::uint32_t middle = add_body(
        "Andromeda Gateway c",
        CelestialBodyType::Planet,
        star,
        2.1 * constants::earth_mass,
        1.35 * constants::earth_radius,
        make_orbit(astronomical_units(1.35), 0.08, 2.1),
        {110, 160, 205}
    );
    const std::uint32_t outer = add_body(
        "Andromeda Gateway d",
        CelestialBodyType::Planet,
        star,
        8.0 * constants::earth_mass,
        3.0 * constants::earth_radius,
        make_orbit(astronomical_units(3.7), 0.12, 4.3),
        {115, 120, 190}
    );

    const auto add_beacon = [&](const std::string& name,
                                std::uint32_t parent_body_id,
                                double orbital_radius,
                                double phase,
                                double activation_radius,
                                double safe_exit_radius) {
        NavigationBeacon beacon;
        beacon.id = next_id();
        beacon.name = name;
        beacon.parent_body_id = parent_body_id;
        beacon.orbit = make_orbit(orbital_radius, 0.0, phase);
        beacon.activation_radius = activation_radius;
        beacon.safe_exit_radius = safe_exit_radius;
        system.navigation_beacons.push_back(beacon);
        return beacon.id;
    };

    andromeda_interstellar_beacon_id = add_beacon(
        "Andromeda Gateway: interstellar beacon 1",
        star,
        astronomical_units(6.0),
        0.35,
        1.0e9,
        140.0e6
    );
    add_beacon("Andromeda Gateway b: beacon 1", inner, 160.0e6, 0.6, 120.0e6, 30.0e6);
    add_beacon("Andromeda Gateway c: beacon 1", middle, 240.0e6, 1.3, 160.0e6, 40.0e6);
    add_beacon("Andromeda Gateway d: beacon 1", outer, 900.0e6, 2.4, 350.0e6, 80.0e6);

    galaxy.star_systems.push_back(system);
}

void Simulation::initialize_navigation_graph(Universe& universe) {
    RouteGraph& graph = universe.navigation_network.route_graph;

    graph.clear();

    for (const Galaxy& galaxy : universe.galaxies) {
        for (const StarSystem& system : galaxy.star_systems) {
            for (const NavigationBeacon& beacon : system.navigation_beacons) {
                graph.add_node({next_id(), beacon.id});
            }
        }
    }

    const auto find_beacon_by_name = [&](const std::string& name) -> const NavigationBeacon* {
        for (const Galaxy& galaxy : universe.galaxies) {
            for (const StarSystem& system : galaxy.star_systems) {
                const auto iterator = std::find_if(
                    system.navigation_beacons.begin(),
                    system.navigation_beacons.end(),
                    [&](const NavigationBeacon& beacon) {
                        return beacon.name == name;
                    }
                );

                if (iterator != system.navigation_beacons.end()) {
                    return &*iterator;
                }
            }
        }

        return nullptr;
    };

    const auto add_edge_pair = [&](const std::string& left_name,
                                   const std::string& right_name,
                                   RouteEdgeType type,
                                   const std::string& name,
                                   double speed,
                                   double risk,
                                   double distance_light_years = 0.0) {
        const NavigationBeacon* left_beacon = find_beacon_by_name(left_name);
        const NavigationBeacon* right_beacon = find_beacon_by_name(right_name);

        if (!left_beacon || !right_beacon) {
            return;
        }

        const RouteNode* left_node = graph.find_node_by_beacon(left_beacon->id);
        const RouteNode* right_node = graph.find_node_by_beacon(right_beacon->id);

        if (!left_node || !right_node) {
            return;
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

        RouteEdge backward = forward;
        backward.from_node_id = right_node->id;
        backward.to_node_id = left_node->id;

        graph.add_edge(forward);
        graph.add_edge(backward);
    };

    add_edge_pair("Mercury: beacon 1", "Venus: beacon 1",
        RouteEdgeType::Standard, "Mercury-Venus standard corridor", 2.5e10, 0.07);
    add_edge_pair("Venus: beacon 1", "Earth: beacon 1",
        RouteEdgeType::Standard, "Venus-Earth standard corridor", 2.5e10, 0.07);
    add_edge_pair("Earth: beacon 1", "Mars: beacon 1",
        RouteEdgeType::Standard, "Earth-Mars standard corridor", 2.5e10, 0.08);
    add_edge_pair("Mars: beacon 1", "Jupiter: beacon 1",
        RouteEdgeType::Standard, "Mars-Jupiter standard corridor", 2.5e10, 0.14);
    add_edge_pair("Jupiter: beacon 1", "Saturn: beacon 1",
        RouteEdgeType::Standard, "Jupiter-Saturn standard corridor", 2.5e10, 0.15);
    add_edge_pair("Saturn: beacon 1", "Uranus: beacon 1",
        RouteEdgeType::Standard, "Saturn-Uranus standard corridor", 2.5e10, 0.17);
    add_edge_pair("Uranus: beacon 1", "Neptune: beacon 1",
        RouteEdgeType::Standard, "Uranus-Neptune standard corridor", 2.5e10, 0.18);
    add_edge_pair("Earth: beacon 1", "Saturn: beacon 1",
        RouteEdgeType::Express, "Earth-Saturn express corridor", 5.0e10, 0.75);
    add_edge_pair("Mars: beacon 1", "Saturn: beacon 1",
        RouteEdgeType::Safe, "Mars-Saturn safe corridor", 2.0e10, 0.10);
    add_edge_pair("Neptune: beacon 1", "Solar System: interstellar beacon 1",
        RouteEdgeType::Standard, "Neptune-Solar interstellar beacon corridor", 2.5e10, 0.20);
    add_edge_pair("Saturn: beacon 1", "Solar System: interstellar beacon 1",
        RouteEdgeType::Risky, "Saturn-Solar interstellar beacon express", 4.5e10, 0.55);

    add_edge_pair("Solar System: interstellar beacon 1", "TRAPPIST-1: interstellar beacon 1",
        RouteEdgeType::Interstellar, "Solar-TRAPPIST-1 interstellar corridor", 1.0, 0.35, 40.5);

    add_edge_pair("TRAPPIST-1: interstellar beacon 1", "TRAPPIST-1 h: beacon 1",
        RouteEdgeType::Standard, "TRAPPIST-1 outer entry corridor", 2.5e10, 0.12);
    add_edge_pair("TRAPPIST-1 h: beacon 1", "TRAPPIST-1 g: beacon 1",
        RouteEdgeType::Standard, "TRAPPIST-1 h-g corridor", 2.5e10, 0.10);
    add_edge_pair("TRAPPIST-1 g: beacon 1", "TRAPPIST-1 f: beacon 1",
        RouteEdgeType::Standard, "TRAPPIST-1 g-f corridor", 2.5e10, 0.09);
    add_edge_pair("TRAPPIST-1 f: beacon 1", "TRAPPIST-1 e: beacon 1",
        RouteEdgeType::Standard, "TRAPPIST-1 f-e corridor", 2.5e10, 0.08);
    add_edge_pair("TRAPPIST-1 e: beacon 1", "TRAPPIST-1 d: beacon 1",
        RouteEdgeType::Standard, "TRAPPIST-1 e-d corridor", 2.5e10, 0.08);
    add_edge_pair("TRAPPIST-1 d: beacon 1", "TRAPPIST-1 c: beacon 1",
        RouteEdgeType::Standard, "TRAPPIST-1 d-c corridor", 2.5e10, 0.09);
    add_edge_pair("TRAPPIST-1 c: beacon 1", "TRAPPIST-1 b: beacon 1",
        RouteEdgeType::Standard, "TRAPPIST-1 c-b corridor", 2.5e10, 0.10);
    add_edge_pair("TRAPPIST-1: interstellar beacon 1", "TRAPPIST-1 e: beacon 1",
        RouteEdgeType::Risky, "TRAPPIST-1 fast inner corridor", 4.5e10, 0.45);
    add_edge_pair("TRAPPIST-1 h: beacon 1", "TRAPPIST-1 e: beacon 1",
        RouteEdgeType::Safe, "TRAPPIST-1 scientific safe corridor", 1.8e10, 0.05);
    add_edge_pair("TRAPPIST-1 e: beacon 1", "TRAPPIST-1 b: beacon 1",
        RouteEdgeType::Express, "TRAPPIST-1 inner express corridor", 4.0e10, 0.30);

    add_edge_pair("Solar System: interstellar beacon 1",
        "Andromeda Gateway: interstellar beacon 1",
        RouteEdgeType::Intergalactic, "Milky Way-Andromeda gateway corridor",
        1.0, 0.70, 2.54e6);
    add_edge_pair("Andromeda Gateway: interstellar beacon 1", "Andromeda Gateway d: beacon 1",
        RouteEdgeType::Standard, "Andromeda outer entry corridor", 2.5e10, 0.16);
    add_edge_pair("Andromeda Gateway d: beacon 1", "Andromeda Gateway c: beacon 1",
        RouteEdgeType::Standard, "Andromeda d-c corridor", 2.5e10, 0.12);
    add_edge_pair("Andromeda Gateway c: beacon 1", "Andromeda Gateway b: beacon 1",
        RouteEdgeType::Standard, "Andromeda c-b corridor", 2.5e10, 0.10);
    add_edge_pair("Andromeda Gateway: interstellar beacon 1", "Andromeda Gateway c: beacon 1",
        RouteEdgeType::Safe, "Andromeda gateway safe corridor", 1.8e10, 0.05);
}

void Simulation::update_universe(double) {
    for (Galaxy& galaxy : universe_state.galaxies) {
        for (StarSystem& system : galaxy.star_systems) {
            orbital_motion.update(system, simulation_time);
        }
    }
}

const CelestialBody* Simulation::find_celestial_body_by_name(
    const std::string& name
) const {
    for (const Galaxy& galaxy : universe_state.galaxies) {
        for (const StarSystem& system : galaxy.star_systems) {
            const auto iterator = std::find_if(
                system.celestial_bodies.begin(),
                system.celestial_bodies.end(),
                [&](const CelestialBody& body) {
                    return body.name == name;
                }
            );

            if (iterator != system.celestial_bodies.end()) {
                return &*iterator;
            }
        }
    }

    return nullptr;
}

Vec2 Simulation::celestial_position_at(std::uint32_t body_id, double time) const {
    const StarSystem* containing_system = nullptr;
    const CelestialBody* body = nullptr;

    for (const Galaxy& galaxy : universe_state.galaxies) {
        for (const StarSystem& system : galaxy.star_systems) {
            body = find_celestial_body(system, body_id);

            if (body) {
                containing_system = &system;
                break;
            }
        }

        if (body) {
            break;
        }
    }

    if (!body || !body->parent_body_id) {
        return {};
    }

    const CelestialBody* parent = find_celestial_body(
        *containing_system,
        *body->parent_body_id
    );

    if (!parent) {
        return {};
    }

    return celestial_position_at(parent->id, time)
        + OrbitalMotionSystem::orbit_position(body->orbit, parent->mass, time);
}

Vec2 Simulation::celestial_velocity_at(std::uint32_t body_id, double time) const {
    const StarSystem* containing_system = nullptr;
    const CelestialBody* body = nullptr;

    for (const Galaxy& galaxy : universe_state.galaxies) {
        for (const StarSystem& system : galaxy.star_systems) {
            body = find_celestial_body(system, body_id);

            if (body) {
                containing_system = &system;
                break;
            }
        }

        if (body) {
            break;
        }
    }

    if (!body || !body->parent_body_id) {
        return {};
    }

    const CelestialBody* parent = find_celestial_body(
        *containing_system,
        *body->parent_body_id
    );

    if (!parent) {
        return {};
    }

    return celestial_velocity_at(parent->id, time)
        + OrbitalMotionSystem::orbit_velocity(body->orbit, parent->mass, time);
}

Vec2 Simulation::sun_position_at(double time) const {
    return celestial_position_at(sun_body_id, time);
}

Vec2 Simulation::sun_velocity_at(double time) const {
    return celestial_velocity_at(sun_body_id, time);
}

RoutePreviewResult Simulation::preview_warp_routes_to_beacon(
    std::uint32_t target_beacon_id,
    RouteCostMode mode
) const {
    const Spacecraft& ship = active_spacecraft();

    if (!ship.alive()) {
        return {false, "Корабль уничтожен", {}};
    }

    if (ship.docked()) {
        return {false, "Перед варп-прыжком нужно отстыковаться", {}};
    }

    if (ship.warp_drive.active()) {
        return {false, "Варп-прыжок уже выполняется", {}};
    }

    const NavigationBeacon* source_beacon = find_nearest_beacon(
        ship.body.position,
        std::numeric_limits<double>::infinity()
    );

    if (!source_beacon
        || (source_beacon->body.position - ship.body.position).length()
            > source_beacon->activation_radius) {
        return {false, "Корабль вне зоны активации маяка", {}};
    }

    const NavigationBeacon* target_beacon = find_beacon(target_beacon_id);

    if (!target_beacon) {
        return {false, "Целевой маяк не найден", {}};
    }

    if (source_beacon->id == target_beacon->id) {
        return {false, "Корабль уже у выбранного маяка", {}};
    }

    const RouteNode* source_node = route_node_for_beacon(source_beacon->id);
    const RouteNode* target_node = route_node_for_beacon(target_beacon->id);

    if (!source_node || !target_node) {
        return {false, "Маяк не подключён к графу маршрутов", {}};
    }

    std::vector<Route> routes = route_planner.find_routes(
        route_graph(),
        source_node->id,
        target_node->id,
        mode,
        3
    );

    if (routes.empty()) {
        return {false, "Маршрут не найден", {}};
    }

    return {true, {}, routes};
}

WarpCommandResult Simulation::start_warp_route(const Route& route) {
    Spacecraft& ship = active_spacecraft();

    if (route.beacon_ids.size() < 2) {
        return {false, "Маршрут пустой"};
    }

    if (!ship.alive()) {
        return {false, "Корабль уничтожен"};
    }

    if (ship.docked()) {
        return {false, "Перед варп-прыжком нужно отстыковаться"};
    }

    if (ship.warp_drive.active()) {
        return {false, "Варп-прыжок уже выполняется"};
    }

    const NavigationBeacon* source_beacon = find_beacon(route.beacon_ids.front());

    if (!source_beacon
        || (source_beacon->body.position - ship.body.position).length()
            > source_beacon->activation_radius) {
        return {false, "Корабль вне зоны стартового маяка"};
    }

    ship.warp_drive = {};
    ship.warp_drive.state = WarpState::Preparing;
    ship.warp_drive.route_beacon_ids = route.beacon_ids;
    ship.warp_drive.preparation_duration = warp_preparation_for(ship, route);

    current_route = route;
    has_current_route = true;

    return {true, {}};
}

WarpCommandResult Simulation::try_start_warp_to_beacon(std::uint32_t target_beacon_id) {
    const RoutePreviewResult preview = preview_warp_routes_to_beacon(
        target_beacon_id,
        RouteCostMode::Balanced
    );

    if (!preview.success || preview.routes.empty()) {
        return {false, preview.error};
    }

    return start_warp_route(preview.routes.front());
}

void Simulation::update_warp_drives(double time_step) {
    for (Spacecraft& ship : spacecraft_list) {
        update_warp_drive(ship, time_step);
    }
}

void Simulation::update_warp_drive(Spacecraft& ship, double time_step) {
    WarpDrive& warp = ship.warp_drive;

    if (!warp.active()) {
        return;
    }

    warp.state_timer += time_step;

    if (warp.state == WarpState::Preparing
        && warp.state_timer >= warp.preparation_duration) {
        warp.state = WarpState::Opening;
        warp.state_timer = 0.0;
        return;
    }

    if (warp.state == WarpState::Opening
        && warp.state_timer >= warp.opening_duration) {
        warp.state = WarpState::Transit;
        warp.state_timer = 0.0;
        return;
    }

    if (warp.state == WarpState::Transit
        && warp.state_timer >= warp.transit_duration) {
        if (!execute_warp_segment(ship)) {
            warp = {};
            has_current_route = false;
            return;
        }

        warp.state = WarpState::Exiting;
        warp.state_timer = 0.0;
        return;
    }

    if (warp.state == WarpState::Exiting
        && warp.state_timer >= warp.exit_duration) {
        warp.state = WarpState::Cooldown;
        warp.state_timer = 0.0;
        return;
    }

    if (warp.state == WarpState::Cooldown
        && warp.state_timer >= warp.cooldown_duration) {
        if (warp.current_route_index + 1 < warp.route_beacon_ids.size()) {
            warp.state = WarpState::Preparing;
            warp.state_timer = 0.0;
            return;
        }

        warp = {};
        has_current_route = false;
    }
}

bool Simulation::execute_warp_segment(Spacecraft& ship) {
    WarpDrive& warp = ship.warp_drive;

    if (warp.current_route_index + 1 >= warp.route_beacon_ids.size()) {
        return false;
    }

    const NavigationBeacon* source = find_beacon(
        warp.route_beacon_ids[warp.current_route_index]
    );
    const NavigationBeacon* target = find_beacon(
        warp.route_beacon_ids[warp.current_route_index + 1]
    );

    if (!source || !target) {
        return false;
    }

    const StarSystem* source_system = find_star_system_for_beacon(source->id);
    const StarSystem* target_system = find_star_system_for_beacon(target->id);
    const Galaxy* source_galaxy = find_galaxy_for_beacon(source->id);
    const Galaxy* target_galaxy = find_galaxy_for_beacon(target->id);

    if (target_system) {
        active_star_system_id = target_system->id;
        ship.current_system_id = target_system->id;
        ship.selected_target.reset();
    }

    Vec2 direction = target->body.position - source->body.position;

    if (source_galaxy && target_galaxy && source_galaxy->id != target_galaxy->id) {
        direction = target_galaxy->universe_position_ly - source_galaxy->universe_position_ly;
    } else if (source_system && target_system && source_system->id != target_system->id) {
        direction = target_system->interstellar_position_ly - source_system->interstellar_position_ly;
    }

    if (direction.length_squared() <= 1e-9) {
        direction = {1.0, 0.0};
    } else {
        direction = direction.normalized();
    }

    ship.previous_position = target->body.position + direction * target->safe_exit_radius;
    ship.body.position = ship.previous_position;
    ship.body.velocity = target->body.velocity + direction * 25.0;
    ship.body.angle = angle_of(direction);
    ship.body.clear_accumulators();
    warp.current_route_index++;

    return true;
}

} // namespace sim
