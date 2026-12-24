#include "sim/world/frontier.hpp"

#include "sim/physics/constants.hpp"
#include "sim/world/orbital_motion.hpp"
#include "spatial/index.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <random>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace sim {
namespace {

using Id = std::uint32_t;

struct Site {
    StarSystem* system;
    double reserves{};
};

double generate_deposits(std::vector<Deposit>& deposits, const StarSystem& system, std::uint64_t seed, Id key) {
    std::seed_seq sequence{static_cast<Id>(seed), static_cast<Id>(seed >> 32), 4U, key};
    std::mt19937_64 random(sequence);
    const auto unit = [&] { return double(random() >> 11) * 0x1.0p-53; };
    double reserves = 0;
    const auto add = [&](Id parent, std::optional<std::size_t> region, double radius) {
        const double phase = unit() * 2 * constants::pi;
        const auto kind = unit() < 0.6 ? Mineral::Ore : Mineral::Ice;
        const auto amount = 100 + random() % 9901;
        const double difficulty = 1 + 4 * unit();
        deposits.push_back({system.id, parent, region, Vec2{std::cos(phase), std::sin(phase)} * radius,
                            kind, amount, difficulty});
        reserves += amount / difficulty;
    };
    for (const auto& body : system.celestial_bodies) {
        if (body.type == CelestialBodyType::Planet || body.type == CelestialBodyType::Satellite)
            add(body.id, {}, body.radius);
    }
    for (std::size_t i = 0; i < system.orbital_regions.size(); ++i) {
        const auto& region = system.orbital_regions[i];
        add(region.parent_body_id, i, std::lerp(region.inner_radius_m, region.outer_radius_m, unit()));
    }
    return reserves;
}

struct Link {
    Id system;
    Id parent;
    double distance;
    double cost;
};

std::vector<Link> expand(const std::map<Id, Site>& sites, Id home, const SettlementPlan& settings) {
    std::vector<spatial::Item> points;
    for (const auto& [id, site] : sites) {
        const auto position = site.system->interstellar_position_ly;
        points.push_back({id, {position.x, position.y}});
    }
    const spatial::KdTree index(std::move(points));
    const auto later = [](const Link& a, const Link& b) {
        return std::tie(a.cost, a.system, a.parent) > std::tie(b.cost, b.system, b.parent);
    };
    std::priority_queue<Link, std::vector<Link>, decltype(later)> queue(later);
    std::map<Id, double> costs;
    std::set<Id> settled;
    std::vector<Link> result;
    queue.push({home, 0, 0, 0});
    costs[home] = 0;
    while (!queue.empty() && result.size() < settings.settlements) {
        const auto current = queue.top();
        queue.pop();
        if (!settled.insert(current.system).second) continue;
        result.push_back(current);
        if (result.size() == settings.settlements) break;
        const auto pos = sites.at(current.system).system->interstellar_position_ly;
        for (auto neighbor : index.query_radius({pos.x, pos.y}, settings.reach_ly)) {
            if (settled.contains(neighbor.id)) continue;
            const double distance = std::hypot(pos.x - neighbor.point.x, pos.y - neighbor.point.y);
            if (distance == 0) continue;
            // Более богатый регион оправдывает больший путь снабжения.
            const double cost = current.cost + distance / (1 + std::log1p(sites.at(neighbor.id).reserves));
            if (costs.contains(neighbor.id) && costs.at(neighbor.id) <= cost) continue;
            costs[neighbor.id] = cost;
            queue.push({neighbor.id, current.system, distance, cost});
        }
    }
    if (result.size() != settings.settlements) throw std::invalid_argument("not enough reachable settlements");
    return result;
}

void connect(NavigationNetwork& graph, Id from, Id to, Id departure, Id arrival, double distance) {
    RouteEdge edge;
    edge.type = RouteEdgeType::Interstellar;
    edge.departure_gate_id = departure;
    edge.arrival_gate_id = arrival;
    edge.estimated_time = std::max(1.0, distance);
    edge.distance_light_years = distance;
    edge.distance = distance * constants::light_year;
    edge.from_node_id = from;
    edge.to_node_id = to;
    graph.add_edge(edge);
    std::swap(edge.from_node_id, edge.to_node_id);
    std::swap(edge.departure_gate_id, edge.arrival_gate_id);
    graph.add_edge(edge);
}

} // namespace

struct Frontier::InitialState {
    BuiltUniverse built;
    std::vector<Deposit> deposits;
    std::vector<Outpost> settlements;
    std::uint32_t seed;
};

Frontier::InitialState Frontier::prepare(const UniversePlan& plan, const SettlementPlan& settings) {
    if (!settings.settlements || (!settings.models && !settings.cargo_capacity) || !settings.demand ||
        !(settings.reach_ly > 0 && settings.reach_ly <= 2e12) ||
        !(settings.replenishment_seconds > 0 && std::isfinite(settings.replenishment_seconds)) ||
        settings.isolated_keys.contains(settings.home_key))
        throw std::invalid_argument("invalid settlement settings");
    InitialState state{build_universe(plan), {}, {}, static_cast<Id>(plan.seed)};
    auto& built = state.built;
    auto& world = built.definition;
    if (!built.origins.contains(settings.home_key)) throw std::invalid_argument("unknown home system");
    for (auto key : settings.isolated_keys)
        if (!built.origins.contains(key)) throw std::invalid_argument("unknown isolated system");
    const auto home = built.origins.at(settings.home_key);
    world.observer_system = home.system_id;
    std::map<Id, Id> keys;
    for (const auto& [key, origin] : built.origins) keys.emplace(origin.system_id, key);
    std::map<Id, Site> sites;
    Id last = 0;
    for (auto& galaxy : world.universe.galaxies) {
        for (auto& system : galaxy.star_systems) {
            last = std::max(last, system.celestial_bodies.back().id);
            const auto key = keys.at(system.id);
            const double yield = generate_deposits(state.deposits, system, plan.seed, key);
            if (built.origins.at(key).galaxy_key == home.galaxy_key && !settings.isolated_keys.contains(key))
                sites.emplace(system.id, Site{&system, yield});
        }
    }
    const auto allocate = [&] {
        if (last >= std::numeric_limits<Id>::max() - 1) throw std::overflow_error("frontier IDs");
        return ++last;
    };
    const auto links = expand(sites, home.system_id, settings);
    const auto models = settings.models ? *settings.models : frontier_models(settings.cargo_capacity, settings.pilot);
    world.catalog = models.catalog;
    if (!world.catalog || !world.catalog->try_get<OrbitControlDefinition>(models.depot)
        || !world.catalog->try_get<FlightControlDefinition>(models.carrier)
        || (settings.pilot && (!models.courier || !world.catalog->try_get<FlightControlDefinition>(*models.courier))))
        throw std::invalid_argument("invalid settlement models");

    // Длительность и грузоподъёмность зависят от перевозчика даже при наличии пилота.
    std::uint64_t capacity = 0;
    const WarpDriveSettings* drive = nullptr;
    const auto inspect = [&](auto&& self, PrototypeId id) -> void {
        if (const auto* bay = world.catalog->try_get<CargoDefinition>(id)) {
            if (bay->lots > std::numeric_limits<std::uint64_t>::max() - capacity)
                throw std::invalid_argument("carrier capacity overflow");
            capacity += bay->lots;
        }
        if (const auto* warp = world.catalog->try_get<WarpDefinition>(id)) drive = &warp->settings;
        for (const auto& part : world.catalog->installations(id)) self(self, part.model);
    };
    inspect(inspect, models.carrier);
    if (!capacity || (!drive && links.size() > 1)) throw std::invalid_argument("carrier cannot supply settlements");
    auto& graph = world.universe.navigation_network;
    std::map<Id, Id> nodes, gates;
    double round_trip = 0;
    for (const auto& link : links) {
        auto& system = *sites.at(link.system).system;
        const auto& star = system.celestial_bodies.front();
        NavigationBeacon beacon;
        beacon.id = allocate();
        beacon.name = system.name + " / Порт";
        beacon.type = NavigationBeaconType::Interstellar;
        beacon.parent_body_id = star.id;
        beacon.activation_radius = 1e6;
        beacon.safe_exit_radius = 5000;
        beacon.orbit.semi_major_axis = 5 * star.radius;
        if (beacon.orbit.semi_major_axis < star.radius + 3e6)
            throw std::invalid_argument("insufficient port clearance");
        system.navigation_beacons.push_back(beacon);
        const auto node = allocate();
        nodes[system.id] = node;
        graph.add_node({node, beacon.id});
        if (link.parent) {
            // Сохраняем ID входной установки, станций и флота для прежних seed.
            gates[system.id] = settings.build_gates ? allocate() : 0;
            round_trip += 2 * (std::max(1.0, link.distance) + drive->nominal_preparation +
                drive->opening_duration + drive->exit_duration +
                drive->cooldown_duration);
        }
        auto orbit = beacon.orbit;
        orbit.initial_true_anomaly = -50000.0 / orbit.semi_major_axis;
        const Id station = allocate();
        world.models.push_back({models.depot, station, system.id,
            OrbitalMotionSystem::orbit_position(orbit, star.mass, 0),
            OrbitalMotionSystem::orbit_velocity(orbit, star.mass, 0), 0, 0, {},
            StationPlacement{star.id, orbit, false}});
        state.settlements.push_back({system.id, beacon.id, station, settings.owner, {}});
    }
    if (settings.start == FleetStart::Autonomous) {
        if (!settings.exporters || settings.exporters > links.size())
            throw std::invalid_argument("invalid producer count");
        auto ranked = links;
        std::stable_sort(ranked.begin(), ranked.end(), [&](const Link& a, const Link& b) {
            return sites.at(a.system).reserves > sites.at(b.system).reserves;
        });
        std::set<Id> producers;
        for (std::size_t i = 0; i < settings.exporters; ++i) producers.insert(ranked[i].system);
        for (auto& port : state.settlements) port.exporter = producers.contains(port.system);
    } else {
        state.settlements.front().exporter = true;
    }
    const double needed = std::max(1.0, std::ceil(round_trip * settings.demand /
        capacity / settings.replenishment_seconds));
    if (!settings.fleet && needed > std::numeric_limits<Id>::max()) throw std::overflow_error("fleet size");
    const auto count = settings.fleet ? *settings.fleet : static_cast<std::size_t>(needed);
    if (count > 9000ULL * links.size()) throw std::invalid_argument("insufficient parking space");
    for (std::size_t i = 0; i < count; ++i) {
        auto& outpost = state.settlements[i % links.size()];
        const auto& system = *sites.at(outpost.system).system;
        const auto& star = system.celestial_bodies.front();
        auto orbit = system.navigation_beacons.front().orbit;
        orbit.initial_true_anomaly = (10000.0 + 100.0 * outpost.ships.size()) / orbit.semi_major_axis;
        const auto ship = allocate();
        world.models.push_back({settings.pilot && !i ? *models.courier : models.carrier, ship, system.id, OrbitalMotionSystem::orbit_position(orbit, star.mass, 0),
            OrbitalMotionSystem::orbit_velocity(orbit, star.mass, 0), 0, 0, {}});
        if (settings.pilot && !i) {
            world.active_ship = ship;
            world.observer_system.reset();
        }
        outpost.ships.push_back(ship);
    }
    // У домашнего узла нет входной линии. Выделяем ему установку после размещения флота.
    if (links.size() > 1) gates[home.system_id] = settings.build_gates ? allocate() : 0;
    for (const auto& link : links) {
        if (link.parent) connect(graph, nodes.at(link.parent), nodes.at(link.system),
            gates.at(link.parent), gates.at(link.system), link.distance);
    }
    return state;
}

Frontier::Frontier(const UniversePlan& plan, const SettlementPlan& settings)
    : Frontier(prepare(plan, settings), settings) {}

Frontier::Frontier(InitialState state, const SettlementPlan& settings)
    : deposits(std::move(state.deposits)), settlements(std::move(state.settlements)),
      sources(std::move(state.built.origins)), simulation(std::move(state.built.definition), state.seed),
      agents(simulation, {24, true, true, settings.scout_interval, settings.idle_scout_sleep}) {
    agents.session_owned = true;
    agents.configure_strategy(settings.owner);
    for (const auto& port : settlements) {
        simulation.set_system_controller(port.system, settings.controller);
        simulation.set_station_policy(port.station, {factions::AccessPolicy::PublicAccess, port.owner});
        for (auto ship : port.ships) simulation.set_ship_faction(ship, port.owner);
        if (!agents.add_depot(port.beacon, 0, 4ULL * settings.demand,
                              port.exporter ? 0 : settings.demand, port.station))
            throw std::logic_error("failed to register generated depot");
    }
    for (std::size_t i = 0; i < deposits.size(); ++i)
        local_deposits[deposits[i].system].push_back(i);
    if (settings.pilot && (!simulation.active_pilot() ||
        (settings.start != FleetStart::Autonomous && settings.start != FleetStart::Parked)))
        throw std::invalid_argument("pilot requires a ship in a parked or autonomous fleet");
    if (settings.start == FleetStart::Autonomous) {
        const double period = std::ceil(settings.replenishment_seconds * travel::ticks_per_second);
        if (!(period >= 1 && period < static_cast<double>(std::numeric_limits<travel::Tick>::max())))
            throw std::invalid_argument("invalid demand interval");
        consumption_period = static_cast<travel::Tick>(period);
        for (const auto& port : settlements) {
            const auto workers = port.ships.size() - std::ranges::count(port.ships, simulation.active_spacecraft_id_value());
            bool scout = workers > 2;
            for (auto id : port.ships) {
                if (id == simulation.active_spacecraft_id_value()) continue;
                if (scout) scouts.push_back(id);
                else carriers.push_back(id);
                scout = false;
            }
        }
    }
    if (settings.start == FleetStart::Survey) {
        for (std::size_t i = 0; i < settlements.size(); ++i) {
            const auto& base = settlements[i];
            const auto& graph = simulation.route_graph();
            const auto* node = graph.find_node_by_beacon(base.beacon);
            const auto outgoing = graph.outgoing_edges(node->id);
            std::size_t next = 0;
            for (auto ship : base.ships) {
                Id target = base.beacon;
                if (!outgoing.empty()) {
                    const auto* edge = graph.find_edge(outgoing[next++ % outgoing.size()]);
                    target = graph.find_node(edge->to_node_id)->beacon_id;
                }
                CivilianTask task{};
                task.id = ship;
                task.role = agents::Role::Scout;
                task.local_charts = true;
                task.objectives = {target};
                if (!agents.assign(ship, std::move(task), base.beacon))
                    throw std::logic_error("failed to assign survey");
            }
        }
    }
    if (settings.start == FleetStart::Delivery || settings.start == FleetStart::InTransit) {
        const auto& home = settlements.front();
        if (home.ships.empty() || settlements.size() < 2) throw std::invalid_argument("delivery requires two ports and a ship");
        const auto ship = home.ships.front();
        const auto known = survey(ship);
        const auto amount = std::min<std::uint64_t>(simulation.find_spacecraft(ship)->cargo_capacity_lots, settings.demand);
        const auto source = std::ranges::find_if(known, [&](auto id) { return deposits[id].remaining >= amount; });
        if (source == known.end() || !extract(ship, *source, amount))
            throw std::invalid_argument("insufficient starting resources");
        orders.push_back(request_supply(ship, settlements[1].beacon));
        // Начинаем в пути только через штатные резервирование, погрузку и вход в варп.
        if (settings.start == FleetStart::InTransit) {
            const auto* actor = simulation.find_spacecraft(ship);
            const auto* order = agents.delivery_order(orders.front());
            while (actor->physically_present()) {
                if (order->status == DeliveryStatus::Denied || simulation.tick() >= 60 * travel::ticks_per_second)
                    throw std::runtime_error("initial delivery could not depart within 60 seconds");
                step();
            }
        }
    }
}

void Frontier::step(const ControlState& controls, std::chrono::steady_clock::time_point* physics_start) {
    agents.require_current_session();
    if (agents.stepped && simulation.tick() <= agents.now) throw std::logic_error("invalid session clock");
    if (consumption_period) organize();
    agents.advance(simulation.tick());
    if (consumption_period) collect_orders();
    activity.surveyed += agents.completed_surveys.size();
    for (auto ship : agents.completed_surveys) survey(ship);
    agents.completed_surveys.clear();
    if (physics_start) *physics_start = std::chrono::steady_clock::now();
    simulation.step(constants::fixed_time_step, controls);
}

std::vector<std::size_t> Frontier::survey(Id ship) {
    const auto* actor = simulation.find_spacecraft(ship);
    agents.require_current_session();
    std::vector<std::size_t> result;
    if (!actor || !actor->alive() || !actor->physically_present()) return result;
    const auto found = local_deposits.find(actor->current_system_id);
    if (found == local_deposits.end()) return result;
    for (auto i : found->second) {
        observations[ship][i] = deposits[i];
        result.push_back(i);
    }
    return result;
}

std::vector<std::size_t> Frontier::known_deposits(Id ship) const {
    agents.require_current_session();
    std::vector<std::size_t> known;
    const auto found = observations.find(ship);
    if (found != observations.end())
        for (const auto& [id, fact] : found->second) known.push_back(id);
    return known;
}

std::optional<Deposit> Frontier::observation(Id ship, std::size_t deposit) const {
    agents.require_current_session();
    const auto observer = observations.find(ship);
    if (observer == observations.end() || !observer->second.contains(deposit)) return {};
    return observer->second.at(deposit);
}

bool Frontier::extract(Id ship, std::size_t deposit, std::uint64_t lots) {
    const auto* actor = simulation.find_spacecraft(ship);
    if (!lots || !actor || !actor->alive() || !actor->physically_present() || !observation(ship, deposit))
        return false;
    auto& site = deposits.at(deposit);
    if (site.system != actor->current_system_id || site.remaining < lots) return false;
    const auto port = std::ranges::find(settlements, site.system, &Outpost::system);
    if (port == settlements.end() || !simulation.station_access_for_ship(ship, port->station) ||
        !agents.logistics.supply(port->beacon, lots)) return false;
    site.remaining -= lots;
    activity.mined += lots;
    observations.at(ship).at(deposit) = site;
    return true;
}

std::uint64_t Frontier::request_supply(Id ship, Id destination_beacon) {
    const auto* actor = simulation.find_spacecraft(ship);
    if (!actor || !actor->alive() || !actor->physically_present()) throw std::invalid_argument("invalid hauler");
    const auto from = std::ranges::find(settlements, actor->current_system_id, &Outpost::system);
    if (from == settlements.end() || from->beacon == destination_beacon || !agents.depots().contains(destination_beacon))
        throw std::invalid_argument("invalid supply endpoints");
    const auto& depot = agents.depots().at(from->beacon);
    const auto amount = std::min({depot.surplus(), agents.depots().at(destination_beacon).shortage(), actor->cargo_capacity_lots});
    if (!amount) throw std::invalid_argument("no matching stock and demand");
    return agents.submit_delivery(ship, from->beacon, destination_beacon, amount, DeliveryPurpose::Supply);
}

} // namespace sim
