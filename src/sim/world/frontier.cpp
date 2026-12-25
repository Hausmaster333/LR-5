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

Vec2 Deposit::offset_at(double parent_mass, double time) const {
    if (!region) return local_position;
    Orbit orbit;
    orbit.semi_major_axis = local_position.length();
    orbit.initial_true_anomaly = std::atan2(local_position.y, local_position.x);
    return OrbitalMotionSystem::orbit_position(orbit, parent_mass, time);
}

namespace {

using Id = std::uint32_t;

struct Site {
    StarSystem* system;
    double reserves{};
    Id galaxy{};
    Vec2 center;
    double orbital_yield{};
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

std::vector<Link> expand(const std::map<Id, Site>& sites, Id home, std::size_t count, double reach) {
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
    while (!queue.empty() && result.size() < count) {
        const auto current = queue.top();
        queue.pop();
        if (!settled.insert(current.system).second) continue;
        result.push_back(current);
        if (result.size() == count) break;
        const auto pos = sites.at(current.system).system->interstellar_position_ly;
        for (auto neighbor : index.query_radius({pos.x, pos.y}, reach)) {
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
    if (result.size() != count) throw std::invalid_argument("not enough reachable settlements");
    return result;
}

struct Lane {
    Id from;
    Id to;
    double distance;
    bool intergalactic{};
};

// Внутри галактики сначала связываем поселения минимальным остовом.
// Ближайшие соседи добавляют обходы даже вдали от плотного ядра.
void local_lanes(std::vector<Lane>& lanes, const std::vector<Link>& ports,
                 const std::map<Id, Site>& sites, const SettlementPlan& settings) {
    if (!settings.local_neighbors) {
        for (const auto& port : ports)
            if (port.parent) lanes.push_back({port.parent, port.system, port.distance});
        return;
    }
    std::vector<worldgen::System> systems;
    std::vector<spatial::Item> points;
    for (const auto& port : ports) {
        const auto& site = sites.at(port.system);
        const auto position = site.system->interstellar_position_ly;
        points.push_back({port.system, {position.x, position.y}});
        systems.push_back({points.back(), site.galaxy, {}, true});
    }
    const auto backbone = worldgen::generate(std::move(systems), {.maximum_range = settings.reach_ly});
    std::set<std::pair<Id, Id>> pairs;
    for (const auto& edge : backbone.connections) pairs.emplace(edge.a, edge.b);
    const spatial::KdTree index(points);
    const auto limit = std::min(settings.local_neighbors, points.size()) + 1;
    for (const auto& point : points) {
        for (auto id : index.nearest(point.point, limit)) {
            if (id != point.id) pairs.insert(std::minmax(point.id, id));
        }
    }
    for (const auto& [a, b] : pairs) {
        const auto d = sites.at(a).system->interstellar_position_ly - sites.at(b).system->interstellar_position_ly;
        if (d.length() <= settings.reach_ly) lanes.push_back({a, b, d.length()});
    }
}

Vec2 universal_position(const Site& site) {
    return site.center + site.system->interstellar_position_ly;
}

struct SettlementNetwork {
    std::vector<Link> ports;
    std::vector<Lane> lanes;
    std::set<Id> producers;
};

SettlementNetwork plan_settlements(const BuiltUniverse& built, const std::map<Id, Site>& sites,
                                   const SettlementPlan& settings) {
    SettlementNetwork network;
    auto& [links, lanes, producers] = network;
    std::set<Id> regions;
    const auto home = built.origins.at(settings.home_key);
    const auto populate = [&](const ColonyPlan& region) {
        if (!built.origins.contains(region.origin_key) || settings.isolated_keys.contains(region.origin_key)
            || !region.settlements) throw std::invalid_argument("invalid colony origin or size");
        const auto origin = built.origins.at(region.origin_key);
        if (!regions.insert(origin.galaxy_key).second) throw std::invalid_argument("duplicate settlement galaxy");
        std::map<Id, Site> local;
        for (const auto& [id, site] : sites)
            if (site.galaxy == origin.galaxy_key) local.emplace(id, site);
        auto ports = expand(local, origin.system_id, region.settlements, settings.reach_ly);
        local_lanes(lanes, ports, local, settings);
        if (origin.galaxy_key != home.galaxy_key) {
            if (!settings.build_gates || !region.corridors || region.corridors > std::min(settings.settlements, ports.size())
                || !std::isfinite(settings.corridor_speed_ly_s) || settings.corridor_speed_ly_s <= 0)
                throw std::invalid_argument("invalid intergalactic corridors");
            // Каждая дополнительная линия должна пережить потерю концов предыдущей.
            std::set<Id> used;
            for (std::size_t i = 0; i < region.corridors; ++i) {
                Lane best{0, 0, std::numeric_limits<double>::infinity(), true};
                for (std::size_t j = 0; j < settings.settlements; ++j) {
                    const auto a = links[j].system;
                    if (used.contains(a)) continue;
                    for (const auto& port : ports) {
                        if (used.contains(port.system)) continue;
                        const auto d = universal_position(sites.at(a)) - universal_position(local.at(port.system));
                        if (d.length() < best.distance) best = {a, port.system, d.length(), true};
                    }
                }
                lanes.push_back(best);
                used.insert(best.from);
                used.insert(best.to);
            }
        }
        links.insert(links.end(), ports.begin(), ports.end());
        if (settings.start == FleetStart::Autonomous) {
            if (!region.exporters || region.exporters > ports.size()) throw std::invalid_argument("invalid producer count");
            std::stable_sort(ports.begin(), ports.end(), [&](const Link& a, const Link& b) {
                if (settings.local_ports) return local.at(a.system).orbital_yield > local.at(b.system).orbital_yield;
                return local.at(a.system).reserves > local.at(b.system).reserves;
            });
            for (std::size_t i = 0; i < region.exporters; ++i) producers.insert(ports[i].system);
        }
    };
    populate({settings.home_key, settings.settlements, settings.exporters});
    for (const auto& region : settings.colonies) populate(region);
    return network;
}

void connect(NavigationNetwork& graph, Id from, Id to, Id departure, Id arrival,
             const Lane& lane, double corridor_speed) {
    const auto distance = lane.distance;
    RouteEdge edge;
    edge.type = lane.intergalactic ? RouteEdgeType::Intergalactic : RouteEdgeType::Interstellar;
    edge.departure_gate_id = departure;
    edge.arrival_gate_id = arrival;
    edge.estimated_time = std::max(1.0, lane.intergalactic ? distance / corridor_speed : distance);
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
    if (!settings.settlements || !settings.demand || settings.export_reserve >= 4ULL * settings.demand ||
        !(settings.reach_ly > 0 && settings.reach_ly <= 2e12) ||
        !(settings.replenishment_seconds > 0 && std::isfinite(settings.replenishment_seconds)) ||
        settings.isolated_keys.contains(settings.home_key))
        throw std::invalid_argument("invalid settlement settings");
    InitialState state{build_universe(plan), {}, {}, static_cast<Id>(plan.seed)};
    auto& built = state.built;
    auto& world = built.definition;
    world.warp_disturbances = settings.warp_disturbances;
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
            const auto begin = state.deposits.size();
            const double yield = generate_deposits(state.deposits, system, plan.seed, key);
            double orbital = 0;
            for (auto i = begin; i < state.deposits.size(); ++i) {
                const auto& field = state.deposits[i];
                if (field.region) orbital += field.remaining / field.difficulty;
            }
            if (!settings.isolated_keys.contains(key))
                sites.emplace(system.id, Site{&system, yield, built.origins.at(key).galaxy_key,
                                              galaxy.universe_position_ly, orbital});
        }
    }
    const auto allocate = [&] {
        if (last >= std::numeric_limits<Id>::max() - 1) throw std::overflow_error("frontier IDs");
        return ++last;
    };
    const auto [links, lanes, producers] = plan_settlements(built, sites, settings);
    const auto& models = settings.models;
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
    constexpr double exit_radius = 1600.;
    constexpr double station_offset = 5200.;
    constexpr double parking_offset = 3100.;
    double round_trip = 0;
    std::map<Id, std::vector<std::size_t>> resources;
    for (std::size_t i = 0; i < state.deposits.size(); ++i)
        resources[state.deposits[i].system].push_back(i);
    std::map<Id, std::size_t> degree;
    for (const auto& lane : lanes) {
        ++degree[lane.from];
        ++degree[lane.to];
    }
    for (const auto& link : links) {
        auto& system = *sites.at(link.system).system;
        const auto& star = system.celestial_bodies.front();
        const auto first = state.settlements.size();
        const auto add_port = [&](const CelestialBody& parent, Orbit orbit, std::optional<std::size_t> site) {
            NavigationBeacon beacon;
            beacon.id = allocate();
            beacon.name = site ? parent.name + (state.deposits[*site].region ? " / Пояс" : " / Орбита")
                               : system.name + " / Порт";
            beacon.type = site ? NavigationBeaconType::Local : NavigationBeaconType::Interstellar;
            beacon.parent_body_id = parent.id;
            beacon.activation_radius = 1e6;
            beacon.safe_exit_radius = exit_radius;
            beacon.orbit = orbit;
            system.navigation_beacons.push_back(beacon);
            const auto node = allocate();
            graph.add_node({node, beacon.id});
            if (!site) {
                nodes[system.id] = node;
                if (system.id != home.system_id) gates[system.id] = settings.build_gates ? allocate() : 0;
            } else {
                const auto& hub = system.navigation_beacons.front();
                const auto position = parent.body.position + OrbitalMotionSystem::orbit_position(orbit, parent.mass, 0);
                const auto origin = star.body.position + OrbitalMotionSystem::orbit_position(hub.orbit, star.mass, 0);
                RouteEdge leg;
                leg.from_node_id = nodes.at(system.id);
                leg.to_node_id = node;
                leg.distance = (position - origin).length();
                leg.estimated_time = std::max(1., leg.distance / constants::astronomical_unit);
                graph.add_edge(leg);
                std::swap(leg.from_node_id, leg.to_node_id);
                graph.add_edge(leg);
            }

            orbit.initial_true_anomaly -= station_offset / orbit.semi_major_axis;
            const Id station = allocate();
            const bool dock_only = settings.dock_only_interval &&
                (state.settlements.size() + 1) % settings.dock_only_interval == 0;
            if (dock_only && !models.dock_only) throw std::invalid_argument("missing dock-only model");
            const bool mine = site && state.deposits[*site].region && producers.contains(system.id) &&
                state.settlements.size() == first + 1 && models.mine;
            auto model = models.depot;
            if (mine) model = *models.mine;
            else if (dock_only) model = *models.dock_only;
            else if (site && state.deposits[*site].mineral == Mineral::Ice && models.fuel) model = *models.fuel;
            else if (site && !producers.contains(system.id) && models.research) model = *models.research;
            world.models.push_back({model, station, system.id,
                parent.body.position + OrbitalMotionSystem::orbit_position(orbit, parent.mass, 0),
                parent.body.velocity + OrbitalMotionSystem::orbit_velocity(orbit, parent.mass, 0), 0, 0, {},
                StationPlacement{parent.id, orbit, site.has_value()}});
            state.settlements.push_back({system.id, beacon.id, station, settings.owner, {}, false, 0, site});
        };
        Orbit hub;
        hub.semi_major_axis = 5 * star.radius;
        if (hub.semi_major_axis < star.radius + 3e6) throw std::invalid_argument("insufficient port clearance");
        add_port(star, hub, {});
        const bool exporting = settings.start == FleetStart::Autonomous ?
            producers.contains(system.id) : system.id == home.system_id;
        if (settings.local_ports) {
            // Выбираем места по доступному запасу. Кольцо и планета могут иметь общий родитель.
            auto candidates = resources[system.id];
            std::stable_sort(candidates.begin(), candidates.end(), [&](auto a, auto b) {
                const auto& left = state.deposits[a];
                const auto& right = state.deposits[b];
                if (exporting && bool(left.region) != bool(right.region)) return bool(left.region);
                return left.remaining / left.difficulty > right.remaining / right.difficulty;
            });
            const auto count = std::min({settings.local_ports, candidates.size(), 1 + degree[system.id] / 2});
            std::set<Id> occupied;
            for (const auto id : candidates) {
                if (state.settlements.size() - first > count) break;
                const auto& deposit = state.deposits[id];
                const auto& body = *find_celestial_body(system, deposit.parent);
                if (!occupied.insert(body.id).second) continue;
                Orbit orbit;
                orbit.semi_major_axis = deposit.region ? deposit.local_position.length() :
                    body.radius + std::max(3e6, body.radius);
                if (orbit.semi_major_axis <= body.radius + 1.0e6) continue;
                orbit.initial_true_anomaly = std::atan2(deposit.local_position.y, deposit.local_position.x) + station_offset / orbit.semi_major_axis;
                add_port(body, orbit, id);
            }
        }
        if (exporting) {
            if (!settings.local_ports) state.settlements[first].exporter = true;
            else if (state.settlements.size() > first + 1) {
                auto& industry = state.settlements[first + 1];
                industry.exporter = state.deposits[*industry.site].region.has_value();
            }
        }
    }
    for (const auto& lane : lanes) {
        const double seconds = lane.intergalactic ? lane.distance / settings.corridor_speed_ly_s : lane.distance;
        round_trip += 2 * (std::max(1.0, seconds) + drive->nominal_preparation +
            drive->opening_duration + drive->exit_duration + drive->cooldown_duration);
    }
    const double needed = std::max(1.0, std::ceil(round_trip * settings.demand /
        capacity / settings.replenishment_seconds));
    if (!settings.fleet && needed > std::numeric_limits<Id>::max()) throw std::overflow_error("fleet size");
    const auto count = settings.fleet ? *settings.fleet : static_cast<std::size_t>(needed);
    // Поперечный строй между доками и зоной выхода из варпа.
    // Ближние корабли не перекрывают подход всему остальному флоту.
    const auto radius = [&](PrototypeId id) {
        const auto* hull = world.catalog->try_get<Hull>(id);
        if (!hull) throw std::invalid_argument("fleet model requires a hull");
        return hull->bounding_radius;
    };
    const double extent = std::max(radius(models.carrier), settings.pilot ? radius(*models.courier) : 0.);
    const double spacing = std::max(180., extent * 2.1);
    // Выход из варпа допускает разброс на половину радиуса вокруг точки выхода.
    const auto clearance = parking_offset - 1.5 * exit_radius;
    if (count && (extent >= clearance || extent + parking_offset + spacing * ((count - 1) / state.settlements.size() / 2 + 1)
                  > sites.at(home.system_id).system->navigation_beacons.front().activation_radius))
        throw std::invalid_argument("insufficient parking space");
    for (std::size_t i = 0; i < count; ++i) {
        auto& outpost = state.settlements[i % state.settlements.size()];
        const auto& system = *sites.at(outpost.system).system;
        const auto& beacon = *find_navigation_beacon(system, outpost.beacon);
        const auto& parent = *find_celestial_body(system, beacon.parent_body_id);
        auto orbit = beacon.orbit;
        const auto rank = outpost.ships.size();
        const auto lateral = (rank % 2 ? 1. : -1.) * ((rank + 1) / 2) * spacing;
        orbit.semi_major_axis += lateral;
        orbit.initial_true_anomaly -= parking_offset / orbit.semi_major_axis;
        const auto ship = allocate();
        const bool miner = outpost.exporter && outpost.site && models.miner && rank < 2;
        const auto model = settings.pilot && !i ? *models.courier : (miner ? *models.miner : models.carrier);
        world.models.push_back({model, ship, system.id,
            parent.body.position + OrbitalMotionSystem::orbit_position(orbit, parent.mass, 0),
            parent.body.velocity + OrbitalMotionSystem::orbit_velocity(orbit, parent.mass, 0), 0, 0, {}});
        if (settings.pilot && !i) {
            world.active_ship = ship;
            world.observer_system.reset();
        }
        outpost.ships.push_back(ship);
    }
    // У домашнего узла нет входной линии. Выделяем ему установку после размещения флота.
    if (links.size() > 1) gates[home.system_id] = settings.build_gates ? allocate() : 0;
    for (const auto& lane : lanes) {
        // Межгалактическая установка независима от местного узла пересадки.
        const auto departure = lane.intergalactic ? allocate() : gates.at(lane.from);
        const auto arrival = lane.intergalactic ? allocate() : gates.at(lane.to);
        connect(graph, nodes.at(lane.from), nodes.at(lane.to), departure, arrival, lane, settings.corridor_speed_ly_s);
    }
    for (auto& port : state.settlements) port.depot = allocate();
    return state;
}

Frontier::Frontier(const UniversePlan& plan, const SettlementPlan& settings)
    : Frontier(prepare(plan, settings), settings) {}

Frontier::Frontier(InitialState state, const SettlementPlan& settings)
    : local_industry(settings.local_ports != 0), work_policy(settings.work_policy), settlements(std::move(state.settlements)),
      sources(std::move(state.built.origins)), simulation(std::move(state.built.definition), state.seed),
      agents(simulation, {24, true, true, settings.scout_interval, settings.idle_scout_sleep, settings.record_history}) {
    auto& deposits = agents.logistics.deposits;
    deposits = std::move(state.deposits);
    agents.session_owned = true;
    agents.configure_strategy(settings.owner);
    for (const auto& port : settlements) {
        auto& world = simulation.world_entities();
        auto& controller = world.emplace<StationController>(world.resolve(port.station));
        controller.depot = port.depot;
        controller.extraction = port.exporter;
        controller.export_reserve = port.exporter ? settings.export_reserve : 0;
        controller.mode = settings.start == FleetStart::Autonomous ? StationControl::Agent : StationControl::Passive;
        simulation.set_system_controller(port.system, settings.controller);
        simulation.set_station_policy(port.station, {factions::AccessPolicy::PublicAccess, port.owner});
        for (auto ship : port.ships) simulation.set_ship_faction(ship, port.owner);
        if (settings.start != FleetStart::Parked) {
            for (const auto ship : port.ships) {
                if (ship == simulation.active_spacecraft_id_value()) continue;
                const auto policy = posting(ship);
                if (policy == WorkPolicy::Uncrewed) continue;
                if (!agents.attach(ship, port.beacon, policy))
                    throw std::invalid_argument("cannot post crew at home port");
                using agents::ActionKind;
                if (!agents.supports_action(ship, ActionKind::Approach) ||
                    !agents.supports_action(ship, ActionKind::Survey) ||
                    (settlements.size() > 1 && !agents.supports_action(ship, ActionKind::Travel)) ||
                    !agents.supports_action(ship, ActionKind::Load))
                    throw std::invalid_argument("fleet model cannot perform startup tasks");
            }
        }
        if ((settings.service_fuel || settings.service_repairs) &&
            !agents.add_service({port.station, port.beacon, settings.service_fuel, settings.service_repairs}))
            throw std::invalid_argument("service station unavailable");
        if (!agents.add_depot({port.depot, port.beacon, port.station}, 0, 4ULL * settings.demand,
                              port.exporter ? 0 : settings.demand))
            throw std::logic_error("failed to register generated depot");
        if (port.exporter && port.site) {
            agents.logistics.inventory.at(port.depot).field = port.site;
            // Первичная геологическая съёмка места установки уже известна владельцу.
            reports[port.owner][*port.site] = deposits[*port.site];
        }
    }
    for (std::size_t i = 0; i < deposits.size(); ++i)
        local_deposits[deposits[i].system].push_back(i);
    if (settings.pilot && !simulation.active_pilot())
        throw std::invalid_argument("pilot requires a ship in a parked or autonomous fleet");
    if (settings.start == FleetStart::Autonomous) {
        const double period = std::ceil(settings.replenishment_seconds * travel::ticks_per_second);
        if (!(period >= 1 && period < static_cast<double>(std::numeric_limits<travel::Tick>::max())))
            throw std::invalid_argument("invalid demand interval");
        consumption_period = static_cast<travel::Tick>(period);
        fleet_owner = settings.owner;
        for (const auto& port : settlements) {
            const auto workers = port.ships.size() - std::ranges::count(port.ships, simulation.active_spacecraft_id_value());
            if (workers > 2) ++scout_quota;
            carriers.insert(carriers.end(), port.ships.begin(), port.ships.end());
        }
    }
}

void Frontier::step(const ControlState& controls, std::chrono::steady_clock::time_point* physics_start) {
    agents.require_current_session();
    if (agents.stepped && simulation.tick() <= agents.now) throw std::logic_error("invalid session clock");
    if (consumption_period) organize();
    agents.advance(simulation.tick());
    if (consumption_period) collect_orders();
    activity.mined += agents.logistics.mobile_mined - activity.mobile_mined;
    activity.mobile_mined = agents.logistics.mobile_mined;
    activity.surveyed += agents.completed_surveys.size();
    for (auto ship : agents.completed_surveys) survey(ship);
    agents.completed_surveys.clear();
    if (physics_start) *physics_start = std::chrono::steady_clock::now();
    simulation.advance_physics(constants::fixed_time_step, controls);
}

const Outpost* Frontier::nearby_port(Id ship) const {
    const auto* actor = simulation.find_spacecraft(ship);
    if (!actor || !actor->physically_present()) return nullptr;
    const Outpost* best = nullptr;
    double distance = std::numeric_limits<double>::infinity();
    for (const auto& port : settlements) {
        if (port.system != actor->current_system_id) continue;
        const auto* beacon = simulation.find_beacon(port.beacon);
        if (!beacon) continue;
        const double separation = (actor->body.position - beacon->body.position).length();
        if (separation <= beacon->activation_radius && separation < distance) {
            best = &port;
            distance = separation;
        }
    }
    return best;
}

const std::map<std::size_t, Deposit>& Frontier::discoveries(factions::FactionId owner) const {
    static const std::map<std::size_t, Deposit> empty;
    const auto found = reports.find(owner);
    return found == reports.end() ? empty : found->second;
}

std::vector<std::size_t> Frontier::survey(Id ship) {
    const auto* actor = simulation.find_spacecraft(ship);
    agents.require_current_session();
    std::vector<std::size_t> result;
    if (!actor || !actor->alive() || !actor->physically_present() ||
        !agents.supports_action(ship, agents::ActionKind::Survey)) return result;
    const auto found = local_deposits.find(actor->current_system_id);
    if (found == local_deposits.end()) return result;
    const auto owner = simulation.ship_faction(ship);
    const auto& world = std::as_const(simulation).world_entities();
    const auto* coverage = world.try_get<SensorCoverage>(world.resolve(ship));
    const auto range = coverage ? std::max(coverage->survey_range, actor->radar_range) : actor->radar_range;
    if (const auto* port = nearby_port(ship)) surveyed_nodes.insert(port->beacon);
    for (auto i : found->second) {
        const auto& site = agents.logistics.deposits[i];
        if (local_industry) {
            const auto* system = simulation.find_star_system(site.system);
            const auto* parent = find_celestial_body(*system, site.parent);
            const auto position = parent->body.position + site.offset_at(parent->mass, simulation.time());
            if ((actor->body.position - position).length() > range) continue;
        }
        observations[ship][i] = site;
        if (owner) reports[*owner][i] = site;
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
    if (local_industry) return false; // В оборудованном порту добыча проходит только через установку или рейс.
    auto& site = agents.logistics.deposits.at(deposit);
    if (site.system != actor->current_system_id || site.remaining < lots ||
        !agents.supports_action(ship, agents::ActionKind::Load)) return false;
    const auto* port = nearby_port(ship);
    if (!port || !simulation.station_access_for_ship(ship, port->station) ||
        !agents.logistics.supply(port->depot, lots, site.mineral)) return false;
    site.remaining -= lots;
    activity.mined += lots;
    observations.at(ship).at(deposit) = site;
    return true;
}

std::uint64_t Frontier::request_supply(Id ship, Id destination_depot) {
    const auto* actor = simulation.find_spacecraft(ship);
    if (!actor || !actor->alive() || !actor->physically_present()) throw std::invalid_argument("invalid hauler");
    const auto* from = nearby_port(ship);
    if (!from || from->depot == destination_depot || !agents.depots().contains(destination_depot))
        throw std::invalid_argument("invalid supply endpoints");
    const auto& depot = agents.depots().at(from->depot);
    const auto amount = std::min({depot.surplus(), agents.depots().at(destination_depot).shortage(), actor->cargo_capacity_lots});
    if (!amount) throw std::invalid_argument("no matching stock and demand");
    return agents.submit_delivery(ship, from->depot, destination_depot, amount, DeliveryPurpose::Supply);
}

} // namespace sim
