#include "sim/models/construction.hpp"
#include "support/orbit_parameters.hpp"
#include "support/test_world.hpp"
#include "sim/world/universe_builder.hpp"

#include "sim/physics/constants.hpp"
#include "sim/world/orbital_motion.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>

namespace fixtures {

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
    HubComplex,
    RelayResearch,
    FarBastion
};

std::uint32_t station_identity(StationModel model) {
    switch (model) {
        case StationModel::HubComplex: return home_station;
        case StationModel::RelayResearch: return relay_station;
        case StationModel::FarBastion: return distant_station;
    }
    throw std::logic_error("fixture unknown station role");
}


struct TestWorld {
    Universe universe_state;
    OrbitalMotionSystem orbital_motion;
    std::shared_ptr<PrototypeCatalog> catalog = std::make_shared<PrototypeCatalog>();
    WorldDefinition scene;
    std::uint32_t next_entity_id = 1;
    std::uint32_t home_system_id{};
    std::uint32_t hub_body_id{};
    std::uint32_t companion_body_id{};
    static constexpr std::uint32_t relay_system_id = 35, relay_station_body = 40;
    static constexpr std::uint32_t distant_system_id = 53, distant_station_body = 56;
    void initialize_universe();
    void initialize_home_system(Galaxy&);
    void add_remote(Galaxy& galaxy, bool distant);
    bool extended{};
    void initialize_navigation_graph(Universe&);
    void initialize_stations();
    ModelPlacement create_station(StationModel, std::uint32_t, std::uint32_t, const Orbit&);
    void initialize_spacecrafts();

    std::uint32_t next_id() {
        // Диапазон каталога станций и кораблей не зависит от числа узлов и ворот.
        if (next_entity_id == home_station) next_entity_id = distant_ship + 1;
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

void TestWorld::initialize_universe() {
    Galaxy milky_way;
    milky_way.id = next_id();
    milky_way.name = "Local";
    milky_way.universe_position_ly = {0.0, 0.0};

    initialize_home_system(milky_way);
    if (extended) add_remote(milky_way, false);
    universe_state.galaxies.push_back(std::move(milky_way));
    if (extended) {
        Galaxy far;
        far.id = 52;
        far.name = "Far";
        far.universe_position_ly = {2.54e6, 0};
        add_remote(far, true);
        universe_state.galaxies.push_back(std::move(far));
    }
    next_entity_id = 200;
    for (auto& galaxy : universe_state.galaxies)
        for (auto& system : galaxy.star_systems) orbital_motion.update(system, 0);
    initialize_navigation_graph(universe_state);
}

void TestWorld::add_remote(Galaxy& galaxy, bool distant) {
    StarSystem system;
    system.id = distant ? distant_system_id : relay_system_id;
    system.name = distant ? "Far Gateway" : "Relay";
    system.interstellar_position_ly = {distant ? 0.0 : 40.5, 0};
    next_entity_id = system.id + 1;
    const auto star = add_body(system, system.name, CelestialBodyType::Star, {},
        2e29, 1e8, {}, {255, 190, 130});
    next_entity_id = distant ? distant_station_body : relay_station_body;
    const auto planet = add_body(system, "Anchor", CelestialBodyType::Planet, star,
        4e24, 5e6, make_orbit(1.2e10, 0.01, 0.5), {165, 160, 155});
    next_entity_id = distant ? 58 : 44;
    add_beacon(system, system.name + ": interstellar beacon 1", star, 6e10, 0.1,
        800e6, 120e6, NavigationBeaconType::Interstellar);
    if (!distant) {
        next_entity_id = 48;
        add_beacon(system, "Relay inner: beacon 1", planet, 120e6, 0, 60e6, 20e6);
        next_entity_id = 51;
        add_beacon(system, "Relay outer: beacon 1", star, 3e10, 1, 200e6, 40e6);
    }
    galaxy.star_systems.push_back(std::move(system));
}

void TestWorld::initialize_home_system(Galaxy& galaxy) {
    StarSystem system;
    system.id = next_id();
    system.name = "Origin";
    system.interstellar_position_ly = {0.0, 0.0};
    home_system_id = system.id;

    const std::uint32_t primary_star_body_id = add_body(system,
        "Primary",
        CelestialBodyType::Star,
        {},
        fixtures::orbit_parameters::home_mass,
        fixtures::orbit_parameters::home_radius,
        {},
        {255, 216, 120}
    );
    const std::uint32_t inner = add_body(system, "Inner", CelestialBodyType::Planet, primary_star_body_id,
        3.3011e23, 2.4397e6, make_orbit(57.909e9, 0.2056, 0.1), {170, 160, 145});
    const std::uint32_t bridge = add_body(system, "Bridge", CelestialBodyType::Planet, primary_star_body_id,
        4.8675e24, 6.0518e6, make_orbit(108.21e9, 0.0068, 1.2), {220, 185, 120});
    const std::uint32_t source_planet = add_body(system, "Source", CelestialBodyType::Planet, primary_star_body_id,
        5.97237e24, 6.371e6, make_orbit(149.598e9, 0.0167, 2.0), {95, 150, 255});
    add_body(system, "Satellite", CelestialBodyType::Satellite, source_planet,
        7.342e22, 1.7374e6, make_orbit(384.4e6, 0.0549, 0.4), {190, 190, 185});
    const std::uint32_t via = add_body(system, "Via", CelestialBodyType::Planet, primary_star_body_id,
        6.4171e23, 3.3895e6, make_orbit(227.956e9, 0.0934, 2.8), {210, 100, 70});
    const std::uint32_t detour = add_body(system, "Detour", CelestialBodyType::Planet, primary_star_body_id,
        1.898e27, 69.911e6, make_orbit(778.479e9, 0.0489, 3.3), {215, 170, 125});
    next_entity_id = hub;
    hub_body_id = add_body(system, "Hub", CelestialBodyType::Planet, primary_star_body_id,
        fixtures::orbit_parameters::hub_mass, fixtures::orbit_parameters::hub_mean_radius,
        make_orbit(1.4335e12, 0.0565, 4.2), {220, 190, 130});
    companion_body_id = add_body(system, "Companion", CelestialBodyType::Satellite, hub_body_id,
        fixtures::orbit_parameters::companion_mass, fixtures::orbit_parameters::companion_mean_radius,
        make_orbit(fixtures::orbit_parameters::companion_orbital_radius, 0.0, 0.0), {180, 165, 130});
    const std::uint32_t outer = add_body(system, "Outer", CelestialBodyType::Planet, primary_star_body_id,
        8.681e25, 25.362e6, make_orbit(2.870972e12, 0.0463, 5.0), {120, 215, 225});
    const std::uint32_t edge_planet = add_body(system, "Edge", CelestialBodyType::Planet, primary_star_body_id,
        1.024e26, 24.622e6, make_orbit(4.5e12, 0.0086, 5.7), {75, 120, 235});
    next_entity_id = inner_beacon;

    add_beacon(system, "Inner: beacon 1", inner, 80.0e6, 0.0, 60.0e6, 15.0e6);
    add_beacon(system, "Bridge: beacon 1", bridge, 160.0e6, 0.4, 100.0e6, 25.0e6);
    add_beacon(system, "Source: beacon 1", source_planet, 180.0e6, 0.8, 120.0e6, 30.0e6);
    add_beacon(system, "Via: beacon 1", via, 140.0e6, 1.2, 100.0e6, 25.0e6);
    add_beacon(system, "Detour: beacon 1", detour, 2.6e9, 1.6, 900.0e6, 120.0e6);
    add_beacon(system,
        "Hub: beacon 1",
        hub_body_id,
        fixtures::orbit_parameters::companion_orbital_radius + 40'000.0,
        206'000.0 / fixtures::orbit_parameters::companion_orbital_radius,
        120'000.0,
        10'000.0
    );
    add_beacon(system, "Outer: beacon 1", outer, 900.0e6, 2.4, 350.0e6, 80.0e6);
    add_beacon(system, "Edge: beacon 1", edge_planet, 700.0e6, 2.8, 300.0e6, 70.0e6);
    add_beacon(system,
        "Origin: interstellar beacon 1",
        primary_star_body_id,
        50.0 * constants::astronomical_unit,
        0.35,
        800'000'000.0,
        120'000'000.0,
        NavigationBeaconType::Interstellar
    );

    galaxy.star_systems.push_back(system);
}

void TestWorld::initialize_navigation_graph(Universe& universe) {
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
        RouteEdgeType::Standard, "Inner-Bridge standard corridor", 2.5e10, 0.07);
    add_edge_pair(27, 28,
        RouteEdgeType::Standard, "Bridge-Source standard corridor", 2.5e10, 0.07);
    add_edge_pair(28, 29,
        RouteEdgeType::Standard, "Source-Via standard corridor", 2.5e10, 0.08);
    add_edge_pair(29, 30,
        RouteEdgeType::Standard, "Via-Detour standard corridor", 2.5e10, 0.14);
    add_edge_pair(30, 31,
        RouteEdgeType::Standard, "Detour-Hub standard corridor", 2.5e10, 0.15);
    add_edge_pair(31, 32,
        RouteEdgeType::Standard, "Hub-Outer standard corridor", 2.5e10, 0.17);
    add_edge_pair(32, 33,
        RouteEdgeType::Standard, "Outer-Edge standard corridor", 2.5e10, 0.18);
    add_edge_pair(28, 31,
        RouteEdgeType::Express, "Source-Hub express corridor", 5.0e10, 0.75);
    add_edge_pair(29, 31,
        RouteEdgeType::Safe, "Via-Hub safe corridor", 2.0e10, 0.10);
    add_edge_pair(33, 34,
        RouteEdgeType::Standard, "Edge-Origin interstellar beacon corridor", 2.5e10, 0.20);
    add_edge_pair(31, 34,
        RouteEdgeType::Risky, "Hub-Origin interstellar beacon express", 4.5e10, 0.55);

    if (!extended) return;
    add_edge_pair(34, 44,
        RouteEdgeType::Interstellar, "Origin-Relay interstellar corridor", 1.0, 0.35, 40.5);

    add_edge_pair(44, 51,
        RouteEdgeType::Standard, "Relay outer entry corridor", 2.5e10, 0.12);
    add_edge_pair(44, 48,
        RouteEdgeType::Risky, "Relay fast inner corridor", 4.5e10, 0.45);
    add_edge_pair(51, 48,
        RouteEdgeType::Safe, "Relay scientific safe corridor", 1.8e10, 0.05);
    add_edge_pair(34, 58,
        RouteEdgeType::Intergalactic, "Local-Far gateway corridor",
        1.0, 0.70, 2.54e6);
}


ModelPlacement TestWorld::create_station(
    StationModel station_class,
    std::uint32_t system_id,
    std::uint32_t parent_body_id,
    const Orbit& orbit
) {
    std::string name;
    double width, height, dry_mass, fuel, shield_radius;
    std::vector<StationCollider> colliders;
    std::vector<DockingPort> ports;
    if (station_class == StationModel::HubComplex) {
        name = "Hub Orbital Complex";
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
        {0, "S-1", {-680.0, -195.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
        {1, "S-2", {-680.0, 195.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
        {2, "S-3", {-140.0, -250.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
        {3, "S-4", {95.0, -250.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
        {4, "S-5", {-140.0, 240.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
        {5, "S-6", {103.0, 240.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
        {6, "M-1", {-630.0, -7.0}, {-1.0, 0.0}, 250.0, 60.0, 300.0, {}},
        {7, "M-2", {-18.0, 340.0}, {0.0, 1.0}, 250.0, 60.0, 300.0, {}},
        {8, "M-3", {-18.0, -330.0}, {0.0, -1.0}, 250.0, 60.0, 300.0, {}},
        {9, "H-1", {680.0, 0.0}, {1.0, 0.0}, 1'000.0, 180.0, 900.0, {}}
        };
    } else if (station_class == StationModel::RelayResearch) {
        name = "Relay E Research Complex";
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
            {0, "S-1", {-480.0, 160.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {1, "S-2", {-480.0, -160.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {2, "S-3", {0.0, 290.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
            {3, "S-4", {0.0, -290.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
            {4, "M-1", {490.0, 0.0}, {1.0, 0.0}, 250.0, 60.0, 300.0, {}},
            {5, "M-2", {-490.0, 0.0}, {-1.0, 0.0}, 250.0, 60.0, 300.0, {}}
        };
    } else {
        name = "Far Gateway Bastion";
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
            {0, "S-1", {-950.0, 300.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {1, "S-2", {-950.0, -300.0}, {-1.0, 0.0}, 80.0, 16.0, 120.0, {}},
            {2, "S-3", {-150.0, 540.0}, {0.0, 1.0}, 80.0, 16.0, 120.0, {}},
            {3, "S-4", {-150.0, -540.0}, {0.0, -1.0}, 80.0, 16.0, 120.0, {}},
            {4, "M-1", {350.0, 540.0}, {0.0, 1.0}, 250.0, 60.0, 300.0, {}},
            {5, "M-2", {350.0, -540.0}, {0.0, -1.0}, 250.0, 60.0, 300.0, {}},
            {6, "H-1", {990.0, 0.0}, {1.0, 0.0}, 1'000.0, 180.0, 900.0, {}}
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
void TestWorld::initialize_stations() {
    Orbit hub_orbit;
    hub_orbit.semi_major_axis = fixtures::orbit_parameters::companion_orbital_radius;
    hub_orbit.initial_true_anomaly = 206'000.0 / fixtures::orbit_parameters::companion_orbital_radius;
    scene.models.push_back(create_station(
        StationModel::HubComplex,
        home_system_id,
        hub_body_id,
        hub_orbit
    ));

    if (!extended) return;
    Orbit relay_orbit;
    relay_orbit.semi_major_axis = 40.0e6;
    relay_orbit.eccentricity = 0.002;
    relay_orbit.initial_true_anomaly = 0.8;
    scene.models.push_back(create_station(
        StationModel::RelayResearch,
        relay_system_id,
        relay_station_body,
        relay_orbit
    ));

    Orbit distant_orbit;
    distant_orbit.semi_major_axis = 120.0e6;
    distant_orbit.eccentricity = 0.005;
    distant_orbit.initial_true_anomaly = 2.1;
    scene.models.push_back(create_station(
        StationModel::FarBastion,
        distant_system_id,
        distant_station_body,
        distant_orbit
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

auto publish_light_models(PrototypeCatalog& models, PrototypeId warp) {
    const auto tank = [&](double capacity) {
        return publish_module(models, "Fuel tank", MountKind::Tank, FuelDefinition{capacity});
    };
    const auto hold = [&](std::uint64_t capacity) {
        return publish_module(models, "Hold", MountKind::Cargo, CargoDefinition{capacity, 0});
    };
    const auto central = motor(models, "Central", EngineRole::Main, 700000, 450, constants::pi / 12);
    const auto left = motor(models, "Left", EngineRole::Left, 160000, 450);
    const auto right = motor(models, "Right", EngineRole::Right, 160000, 450);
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

    for (auto role : {CivilianModelRole::Coaster, CivilianModelRole::Scout, CivilianModelRole::Hauler}) {
        auto vessel = models.create("Civilian coast");
        vessel.apply(light);
        vessel.emplace<CivilianModelRole>(role);
        vessel.emplace<Hull>("Civilian coast", 30.0, 18.0, 15.0);
        vessel.emplace<CollisionShape>(std::vector<CircleCollider>{{{}, 15}});
        if (role != CivilianModelRole::Coaster) vessel.apply(motors);
        if (role == CivilianModelRole::Hauler) vessel.mount("cargo", hold(8));
        models.publish(std::move(vessel));
    }
    return std::pair{light, motors};
}

void TestWorld::initialize_spacecrafts() {
    auto& models = *catalog;
    const auto warp = publish_module(models, "Warp drive", MountKind::WarpDrive,
        WarpDefinition{{1, 1, 3, 6, 0.7}, {1e9}}, {Connection::Power});
    const auto turret = publish_module(models, "Railgun mount", MountKind::Turret,
        TurretSpecification{constants::pi / 2}, {Connection::Power});
    const auto tank = [&](double capacity) {
        return publish_module(models, "Fuel tank", MountKind::Tank, FuelDefinition{capacity});
    };
    const auto launcher = [&](double reload) {
        return publish_module(models, "Launcher", MountKind::Launcher, LauncherDefinition{{}, reload});
    };
    const auto small_hold = publish_module(models, "Hold", MountKind::Cargo, CargoDefinition{1, 0});
    const auto [light, motors] = publish_light_models(models, warp);

    auto fighter = models.create("Interceptor");
    fighter.apply(light);
    fighter.apply(motors);
    fighter.emplace<Hull>("INTERCEPTOR", 30.0, 18.0, 16.0);
    fighter.emplace<CollisionShape>(std::vector<CircleCollider>{{{-5, 0}, 9}, {{7, 0}, 7}});
    fighter.mount("cargo", small_hold);
    fighter.mount("launcher", launcher(0.55));
    const auto interceptor = publish_armed(models, std::move(fighter), {8, 16, 0}, MissileSpecification{},
        MissileSpecification{400, 210, 30000, 300, 2, 10000, constants::pi, 30}, {});


    auto cruiser = models.create("Medium cruiser");
    cruiser.emplace<FlightControlDefinition>();
    cruiser.emplace<Hull>("MEDIUM CRUISER", 250.0, 100.0, 130.0);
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
        MissileSpecification{400, 210, 30000, 300, 2, 25000, constants::pi, 30}, RailgunSpecification{});

    auto battleship = models.create("Heavy battleship");
    battleship.emplace<FlightControlDefinition>();
    battleship.emplace<Hull>("HEAVY BATTLESHIP", 800.0, 320.0, 430.0);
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
        MissileSpecification{20000, 12000, 4e6, 450, 4, 0, constants::pi / 4, 90},
        MissileSpecification{35000, 23000, 7e6, 480, 6, 60000, constants::pi / 4, 120},
        RailgunSpecification{5000, 6000, 2.5, 20, 1});

    const auto berth = [&](PrototypeId design, std::uint32_t id, std::uint32_t system,
        std::uint32_t station, std::size_t port, std::optional<std::string> name = {}) {
        scene.models.push_back({design, id, system, {}, {}, 0, 0, {}, {}, {}, {}, std::move(name)});
        scene.initial_docking.push_back({id, station, port});
    };
    berth(interceptor, cargo_ship, home_system_id, home_station, 2);
    berth(medium, scout_ship, home_system_id, home_station, 7);
    berth(heavy, heavy_ship, home_system_id, home_station, 9);
    if (!extended) return;
    berth(medium, relay_ship, relay_system_id, relay_station, 4, "RELAY RESEARCH CRUISER");
    berth(heavy, distant_ship, distant_system_id, distant_station, 6, "FAR GUARD BATTLESHIP");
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

sim::WorldDefinition transit_world() {
    sim::UniversePlan plan;
    plan.galaxies = {{9, "Reference", {}, {}, 0, 1}};
    auto scene = sim::build_universe(plan);
    scene.definition.observer_system = scene.origins.at(0).system_id;
    auto models = std::make_shared<sim::PrototypeCatalog>();
    const auto drive = sim::publish_module(*models, "Drive", sim::MountKind::WarpDrive,
        sim::WarpDefinition{{1, 1, 3, 6, 0.7}, {1e9}}, {sim::Connection::Power});
    publish_light_models(*models, drive);
    scene.definition.catalog = std::move(models);
    return std::move(scene.definition);
}

sim::WorldDefinition port_world(bool extended) {
    TestWorld builder;
    builder.extended = extended;
    builder.initialize_universe();
    builder.initialize_stations();
    builder.initialize_spacecrafts();
    auto world = std::move(builder.scene);
    world.universe = std::move(builder.universe_state);
    world.active_ship = cargo_ship;
    world.catalog = std::move(builder.catalog);
    world.circular_pair = sim::CircularPairDefinition{builder.home_system_id, builder.hub_body_id,
        builder.companion_body_id, fixtures::orbit_parameters::companion_orbital_radius, 0.0, "Гигант", "Спутник"};
    world.initial_orbit_stations = {home_station};
    if (extended) world.initial_orbit_stations.insert(world.initial_orbit_stations.end(),
        {relay_station, distant_station});
    world.initial_field_stations = world.initial_orbit_stations;
    return world;
}

namespace {

void assign_beacon_start(sim::WorldDefinition& profile, std::uint32_t ship_id, std::uint32_t beacon) {
    auto ship = std::ranges::find(profile.models, ship_id, &sim::ModelPlacement::id);
    if (ship == profile.models.end()) throw std::logic_error("fixture required ship missing");
    std::erase_if(profile.initial_docking, [ship_id](const sim::InitialDockingPlacement& placement) {
        return placement.ship == ship_id;
    });
    profile.beacon_placements.push_back({ship_id, beacon});
}

} // namespace

void reset_at_beacon(sim::Simulation& simulation, std::uint32_t seed, std::uint32_t beacon,
    bool clear_asteroids) {
    auto profile = port_world();
    assign_beacon_start(profile, profile.active_ship, beacon);
    if (clear_asteroids) profile.initial_field_stations.clear();
    simulation.reset(std::move(profile), seed);
}

} // namespace fixtures
