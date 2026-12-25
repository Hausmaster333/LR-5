#include <sim/world/frontier.hpp>

#include <algorithm>
#include <iterator>
#include <cmath>
#include "../agents/work_rules.hpp"
#include <set>
#include <unordered_set>
#include <utility>

namespace sim {

void Frontier::collect_orders() {
    // Квитанции стратегии и диспетчера принадлежат одному журналу с последовательными ID.
    while (agents.delivery_order(last_order + 1)) {
        pending_orders.push_back(last_order + 1);
        ++last_order;
    }
    activity.in_cargo = 0;
    std::erase_if(pending_orders, [&](auto id) {
        const auto& order = *agents.delivery_order(id);
        switch (order.status) {
            case DeliveryStatus::Queued:
            case DeliveryStatus::Reserved:
                return false;
            case DeliveryStatus::InCargo:
                activity.in_cargo += order.amount;
                return false;
            case DeliveryStatus::Delivered:
                ++activity.delivered;
                if (order.delivered_at_dock) ++activity.dock_deliveries;
                else ++activity.terminal_deliveries;
                break;
            default:
                ++activity.rejected;
                break;
        }
        return true;
    });
    activity.active_orders = pending_orders.size();
}

// Пересматриваем состав раз в секунду. Сохраняем действующих разведчиков,
// свободные места получают оснащённые корабли с завершённой работой.
WorkPolicy Frontier::posting(std::uint32_t ship) const {
    return work_policy ? work_policy(ship) : WorkPolicy::Dispatch;
}

void Frontier::refresh_fleet() {
    const auto eligible = [&](std::uint32_t id) {
        const auto* ship = simulation.find_spacecraft(id);
        return ship && ship->alive() && id != simulation.active_spacecraft_id_value() &&
            simulation.ship_faction(id) == fleet_owner && agents.missions.contains(id);
    };
    std::erase_if(scouts, [&](auto id) {
        return !eligible(id) || !agents.supports_action(id, agents::ActionKind::Survey) ||
            !agents.supports_action(id, agents::ActionKind::Travel);
    });
    std::erase_if(carriers, [&](auto id) { return !eligible(id); });

    // Обход ECS даёт новых владельцев и построенные борта. Порядок уже
    // работающих перевозчиков сохраняется, в том числе при смене системы.
    std::unordered_set<std::uint32_t> members;
    members.reserve(simulation.spacecrafts().size());
    members.insert(scouts.begin(), scouts.end());
    members.insert(carriers.begin(), carriers.end());
    for (const auto& ship : simulation.spacecrafts()) {
        if (members.contains(ship.id) || !ship.alive() || ship.id == simulation.active_spacecraft_id_value() ||
            simulation.ship_faction(ship.id) != fleet_owner) continue;
        if (!agents.missions.contains(ship.id)) {
            const auto policy = posting(ship.id);
            if (policy == WorkPolicy::Uncrewed) continue;
            const auto* port = nearby_port(ship.id);
            if (!port || !agents.attach(ship.id, port->beacon, policy)) continue;
        }
        carriers.push_back(ship.id);
    }

    if (!scout_quota) return;
    // Последний грузовой борт нужен снабжению. Уже начатую разведку он
    // закончит сам, диспетчер возьмёт его только после завершения задания.
    const auto hauler = [&](auto id) {
        return agents.can_transport(id, fleet_owner) &&
            (settlements.size() == 1 || agents.supports_action(id, agents::ActionKind::Travel));
    };
    const auto reserve = std::find_if(carriers.rbegin(), carriers.rend(), hauler);
    std::optional<std::uint32_t> retained;
    if (reserve != carriers.rend()) {
        retained = *reserve;
    } else if (const auto scout = std::ranges::find_if(scouts, hauler); scout != scouts.end()) {
        retained = *scout;
        carriers.push_back(*scout);
        scouts.erase(scout);
    }
    if (scouts.size() >= scout_quota) return;
    std::set<std::uint32_t> origins;
    for (auto id : scouts) origins.insert(simulation.find_spacecraft(id)->current_system_id);
    std::erase_if(carriers, [&](auto id) {
        if (scouts.size() >= scout_quota || id == retained) return false;
        const auto* ship = simulation.find_spacecraft(id);
        if (!ship->physically_present() || ship->warp_drive.active() || ship->docking_assist ||
            !agents.supports_action(id, agents::ActionKind::Survey) ||
            !agents.supports_action(id, agents::ActionKind::Travel) ||
            !agents.supports_action(id, agents::ActionKind::Approach) ||
            !agents.can_dispatch_for(id, fleet_owner) || agents.critical_for_service(*ship) || !origins.insert(ship->current_system_id).second)
            return false;
        scouts.push_back(id);
        return true;
    });
}

// Свободная экспедиция начинается между заданиями. Для выбора цели достаточно
// положения звезды и эфемерид тела. Сведения о недрах появляются только после съёмки.
bool Frontier::explore_frontier(std::uint32_t id, const Outpost* port) {
    const auto* ship = simulation.find_spacecraft(id);
    const auto agent = agents.inspect(id);
    if (!agent || agent->permit.owner != agents::Controller::Agent || !agents.can_dispatch_for(id, fleet_owner))
        return false;
    constexpr auto profile = survey_drive;
    const auto trip = trips.find(id);
    const auto current = ship->current_system_id;
    if (trip == trips.end() && !port) return false;
    if (trip != trips.end()) {
        auto& path = trip->second.path;
        const auto here = std::ranges::find(path, current);
        if (here == path.end()) {
            trips.erase(trip);
            return false;
        }
        // Укорачиваем обратный путь только после подтверждённого прибытия.
        path.erase(std::next(here), path.end());
        if (charted_systems.insert(current).second) {
            survey(id);
            ++activity.explored_systems;
            ++activity.surveyed;
        }
    }

    const auto jump = [&](const WorldSystem& target) {
        const auto& bodies = target.celestial_bodies;
        const auto& body = bodies.size() > 1 ? bodies[1] : bodies.front();
        return simulation.start_expedition(id, target.id, {body.radius + 3e6, 0}, profile, body.id).success;
    };
    // Запас на новый участок в обе стороны и на каждый предыдущий шаг к дому.
    const auto depth = trip == trips.end() ? 0 : trip->second.path.size();
    if (!agents.critical_for_service(*ship) &&
        ship->warp_energy_j >= (depth + 2) * profile.range * profile.joules_per_unit) {
        const auto* source = simulation.map_system(current);
        const WorldSystem* target = nullptr;
        double best = profile.range;
        for (auto system : simulation.nearby_systems(current, profile.range)) {
            const auto* candidate = simulation.map_system(system);
            if (simulation.regional_weather(current, system, id).blocked) continue;
            if (!candidate->navigation_beacons.empty() || charted_systems.contains(system) ||
                std::ranges::any_of(trips, [&](const auto& item) { return item.second.path.back() == system; })) continue;
            const double distance = (source->interstellar_position_ly - candidate->interstellar_position_ly).length();
            if (distance <= best) {
                best = distance;
                target = candidate;
            }
        }
        if (target && jump(*target)) {
            if (trip == trips.end()) trips.emplace(id, ScoutTrip{port->beacon, {target->id}});
            else trip->second.path.push_back(target->id);
            return true;
        }
    }
    if (trip == trips.end()) return false;
    const auto& route = trip->second;
    if (depth > 1) {
        jump(*simulation.map_system(route.path[depth - 2]));
    } else {
        const auto* home = simulation.map_system_for_beacon(route.home_beacon);
        simulation.start_expedition(id, home->id, {0, 12000}, profile, route.home_beacon);
    }
    return true;
}

void Frontier::explore(const std::set<std::uint32_t>& queued) {
    std::erase_if(trips, [&](const auto& entry) {
        return std::ranges::find(scouts, entry.first) == scouts.end();
    });
    const auto& graph = simulation.route_graph();
    for (auto id : scouts) {
        if (queued.contains(id)) continue;
        const auto* ship = simulation.find_spacecraft(id);
        if (!ship || !ship->alive() || !ship->physically_present() || ship->warp_drive.active() ||
            !agents.can_dispatch_for(id, fleet_owner) || agents.critical_for_service(*ship) || id == simulation.active_spacecraft_id_value()) continue;
        const auto* port = nearby_port(id);
        if (local_industry && agents.inspect(id)->role == agents::Role::Scout && explore_frontier(id, port)) continue;
        if (!port) continue;
        const auto* node = graph.find_node_by_beacon(port->beacon);
        if (!node) continue;
        const auto edges = graph.outgoing_edges(node->id);
        if (edges.empty() || task_sequence == 0x7fffffffU) continue;
        const auto offset = (simulation.tick() / travel::ticks_per_second + id) % edges.size();
        auto target = port->beacon;
        for (std::size_t i = 0; i < edges.size(); ++i) {
            const auto* edge = graph.find_edge(edges[(offset + i) % edges.size()]);
            target = graph.find_node(edge->to_node_id)->beacon_id;
            const auto* system = simulation.map_system_for_beacon(target);
            if (!system) continue;
            if (local_industry) {
                if (!surveyed_nodes.contains(target)) break;
                continue;
            }
            const auto& known = observations[id];
            if (std::ranges::none_of(known, [&](const auto& entry) {
                return entry.second.system == system->id;
            })) break;
        }
        CivilianTask task{};
        task.id = ++task_sequence;
        task.role = agents::Role::Scout;
        task.source = WorkSource::Exploration;
        task.local_charts = true;
        task.objectives = {target};
        agents.assign(id, std::move(task), port->beacon);
    }
}

Vec2 Frontier::market_position(std::uint32_t system) const {
    return simulation.map_galaxy_for_system(system)->universe_position_ly +
        simulation.map_system(system)->interstellar_position_ly;
}

// Сравнение предложений не резервирует партии. Окончательная проверка маршрута и
// остатка выполняется при обработке очереди, вместе с прямыми приказами.
bool Frontier::take_offer(std::uint32_t id, const Outpost& origin, Offer& offer,
                          std::map<std::uint32_t, Demand>& demand) {
    if (!agents.depot_available(id, offer.port->depot)) return false;
    const auto policy = agents.missions.at(id).knowledge.policy;
    const auto* body = simulation.find_spacecraft(id);
    const auto pickup = market_position(offer.port->system);
    std::vector<agents::GoalCandidate> choices;
    choices.reserve(demand.size());
    for (const auto& [destination, request] : demand) {
        if (destination == offer.port->depot ||
            (policy != WorkPolicy::Initiative && !request.published)) continue;
        const auto& depot = agents.depots().at(destination);
        const auto* system = simulation.map_system_for_beacon(depot.beacon);
        if (!system || !agents.depot_available(id, destination)) continue;
        const auto distance = (market_position(system->id) - pickup).length();
        const auto amount = std::min({offer.supply, request.amount, body->cargo_capacity_lots});
        if (!amount || ((!body->warp_available() || body->warp_energy_j <= 0) &&
            (origin.beacon != offer.port->beacon || depot.beacon != offer.port->beacon))) continue;
        double value = -distance;
        if (policy != WorkPolicy::Dispatch) {
            // Перевозчик ценит загрузку и короткий путь, снабженец — глубину дефицита.
            const auto load = double(amount) / body->cargo_capacity_lots;
            const auto urgency = double(request.amount) / std::max<std::uint64_t>(1, depot.desired);
            const auto haul = distance + (market_position(origin.system) - pickup).length();
            const auto cost = std::log1p(haul);
            value = policy == WorkPolicy::Contracts ? 100 * load - 8 * cost :
                120 * urgency + 25 * load - 5 * cost;
            if (value <= 0) continue;
        }
        choices.push_back({destination, agents::NeedLevel::Normal,
            static_cast<int>(std::clamp(value * 100., -1e9, 1e9)), true});
    }
    const auto destination = agents::choose_goal(choices, agents::NeedLevel::Normal, {}, 0).id;
    if (!destination) return false;
    const auto source = policy == WorkPolicy::Contracts ? WorkSource::Contract :
        policy == WorkPolicy::Initiative ? WorkSource::Shortage : WorkSource::Dispatcher;
    auto& shortage = demand.at(*destination).amount;
    const auto amount = std::min({offer.supply, shortage, body->cargo_capacity_lots});
    agents.enqueue_delivery(id, offer.port->depot, *destination, amount, offer.purpose,
        fleet_owner, std::nullopt, source);
    offer.supply -= amount;
    shortage -= amount;
    if (!shortage) demand.erase(*destination);
    return true;
}

void Frontier::organize() {
    const auto now = simulation.tick();
    if (now && now % consumption_period == 0) {
        for (const auto& [id, depot] : agents.depots()) {
            const auto amount = std::min(depot.desired, depot.stock - depot.reserved_out);
            if (agents.logistics.consume(id, amount)) activity.consumed += amount;
        }
    }
    if (now % travel::ticks_per_second) return;
    refresh_fleet();
    // FIFO резервирует на тике. Здесь учитываем ещё не разобранные предложения.
    std::map<std::uint32_t, std::uint64_t> incoming, outgoing;
    std::set<std::uint32_t> queued;
    for (const auto& intent : agents.strategy_queue) {
        const auto* receipt = agents.delivery_order(intent.id);
        if (!receipt || receipt->status != DeliveryStatus::Queued) continue;
        const auto& order = *receipt;
        if (!order.amount ||
            !agents.depots().contains(order.source) || !agents.depots().contains(order.destination) ||
            order.source == order.destination || !agents.authorized(intent, order)) continue;
        const auto& source = agents.depots().at(order.source);
        if (order.amount > source.stock - source.reserved_out - outgoing[order.source] ||
            !queued.insert(order.ship).second) continue;
        outgoing[order.source] += order.amount;
        auto& pending = incoming[order.destination];
        pending += std::min(order.amount, agents.depots().at(order.destination).shortage() - pending);
    }

    // Подтверждённый игроком рейс может ждать обработки на границе секунды.
    explore(queued);

    // Свободные перевозчики сначала обслуживают собственный порт.
    std::set<std::uint32_t> returning;
    std::map<std::uint32_t, std::vector<std::uint32_t>> free_ships;
    for (std::size_t i = 0; i < carriers.size(); ++i) {
        const auto id = carriers[(i + now / travel::ticks_per_second) % carriers.size()];
        if (queued.contains(id)) continue;
        if (!agents.can_dispatch_for(id, fleet_owner)) {
            const auto mission = agents.missions.find(id);
            if (mission && mission->assignment.task.reposition && !agents.complete(id)) {
                const auto* actor = simulation.find_spacecraft(id);
                if (actor && actor->alive()) returning.insert(mission->assignment.task.pickup);
            }
            continue;
        }
        const auto* ship = simulation.find_spacecraft(id);
        const auto need = civilian_rules::assess_needs(*ship);
        if (!ship->physically_present() || need.mandatory) continue;
        if (const auto* port = nearby_port(id)) free_ships[port->beacon].push_back(id);
    }
    plan_stations(incoming, outgoing);
    std::map<std::uint32_t, Demand> demand;
    for (const auto& port : settlements) {
        const auto* controller = station_controller(port.station);
        if (controller && controller->decision.requested) {
            demand.emplace(port.depot, Demand{controller->decision.requested, true});
        } else if (port.owner == fleet_owner) {
            // Внутренний дефицит известен владельцу даже без публичной заявки.
            const auto deficit = agents.depots().at(port.depot).shortage();
            if (deficit > incoming[port.depot])
                demand.emplace(port.depot, Demand{deficit - incoming[port.depot], false});
        }
    }

    std::map<std::uint32_t, std::uint32_t> miners;
    for (const auto& port : settlements) {
        const auto& depot = agents.depots().at(port.depot);
        auto& local = free_ships[port.beacon];
        // Местная добыча пополняет экспортный склад только при наличии места.
        const auto* controller = station_controller(port.station);
        if (port.site) {
            if (controller && controller->decision.mine) {
                auto& world = simulation.world_entities();
                produce(port, world.get<StationController>(world.resolve(port.station)));
                // Добытчик везёт новую партию непосредственно получателю.
                // Запас платформы и её исходящие резервы эта операция не расходует.
                const auto* site = agents.logistics.field(depot);
                if (!site) continue;
                Offer extraction{&port, site->available(), DeliveryPurpose::Extraction};
                auto& available = extraction.supply;
                // После разгрузки добытчик может вернуться к установке с другого узла системы.
                for (const auto& origin : settlements) {
                    if (!available || demand.empty()) break;
                    if (origin.system != port.system) continue;
                    auto& pool = free_ships[origin.beacon];
                    for (auto it = pool.begin(); it != pool.end() && available && !demand.empty();) {
                        const auto id = *it;
                        if (!mining_rig(world, id)) {
                            ++it;
                            continue;
                        }
                        if (take_offer(id, origin, extraction, demand)) it = pool.erase(it);
                        else ++it;
                    }
                }
            }
            continue;
        }
        if (controller && controller->decision.mine && !local.empty()) {
            const auto candidate = std::ranges::find_if(local.rbegin(), local.rend(), [&](auto id) {
                return agents.supports_action(id, agents::ActionKind::Survey);
            });
            if (candidate == local.rend()) continue;
            const auto miner = *candidate;
            if (local_deposits.contains(port.system) && std::ranges::any_of(local_deposits.at(port.system),
                    [&](auto site) { return agents.logistics.deposits[site].remaining > 0; })) {
                miners.emplace(port.beacon, miner);
                local.erase(std::next(candidate).base());
            }
            const auto room = depot.capacity - depot.stock - depot.reserved_in;
            if (room) {
                for (auto site : survey(miner)) {
                    const auto amount = std::min({room, agents.logistics.deposits[site].remaining,
                        simulation.find_spacecraft(miner)->cargo_capacity_lots});
                    if (extract(miner, site, amount)) break;
                }
            }
        }
    }
    const auto second = now / travel::ticks_per_second;
    for (std::size_t offset = 0; offset < settlements.size(); ++offset) {
        const auto& port = settlements[(second + offset) % settlements.size()];
        const auto& depot = agents.depots().at(port.depot);
        auto& local = free_ships[port.beacon];
        const auto available = depot.stock - depot.reserved_out - outgoing[port.depot];
        const auto* controller = station_controller(port.station);
        if (!controller || !controller->decision.offer || available <= depot.desired || demand.empty()) continue;
        if (available - depot.desired <= controller->export_reserve) continue;
        Offer offer{&port, available - depot.desired - controller->export_reserve, DeliveryPurpose::Supply};
        auto& surplus = offer.supply;
        // Предложение ещё не резерв. Не обещаем одну партию дважды в одном проходе.
        while (surplus && !demand.empty()) {
            auto* pool = &local;
            const Outpost* from = &port;
            if (pool->empty()) {
                const auto origin = market_position(port.system);
                double best = 0;
                for (const auto& candidate : settlements) {
                    auto& candidates = free_ships[candidate.beacon];
                    if (candidates.empty()) continue;
                    const auto delta = market_position(candidate.system) - origin;
                    if (pool->empty() || delta.length_squared() < best) {
                        best = delta.length_squared();
                        pool = &candidates;
                        from = &candidate;
                    }
                }
                if (pool->empty()) {
                    const auto miner = miners.find(port.beacon);
                    if (miner == miners.end()) break;
                    local.push_back(miner->second);
                    miners.erase(miner);
                }
            }
            const auto id = pool->back();
            if (port.site && controller->decision.mine && surplus < simulation.find_spacecraft(id)->cargo_capacity_lots &&
                depot.stock + depot.reserved_in < depot.capacity) break;
            pool->pop_back();
            take_offer(id, *from, offer, demand);
        }
    }

    // Возвращаем свободную смену к пустому складу реальным рейсом без груза.
    for (const auto& port : settlements) {
        const auto* controller = station_controller(port.station);
        if (port.site || !controller || !controller->decision.mine || miners.contains(port.beacon) || returning.contains(port.beacon) ||
            agents.depots().at(port.depot).stock > controller->export_reserve ||
            !free_ships[port.beacon].empty() || !local_deposits.contains(port.system)) continue;
        if (std::ranges::none_of(local_deposits.at(port.system),
                [&](auto site) { return agents.logistics.deposits[site].remaining > 0; })) continue;
        for (const auto& from : settlements) {
            auto& pool = free_ships[from.beacon];
            if (from.exporter || pool.empty()) continue;
            if (position_idle(pool.back(), from, &port)) {
                returning.insert(port.beacon);
                pool.pop_back();
                break;
            }
        }
    }

    // По одной свободной смене на порт и интервал. Избыточный флот остаётся на орбите.
    const Outpost* forecast = nullptr;
    if (!demand.empty()) {
        for (const auto& port : settlements) {
            const auto* station = station_controller(port.station);
            if (station && station->decision.mine && !returning.contains(port.beacon) &&
                free_ships[port.beacon].empty() && agents.depots().at(port.depot).surplus()) {
                forecast = &port;
                break;
            }
        }
    }
    for (const auto& port : settlements) {
        auto& pool = free_ships[port.beacon];
        if (pool.empty()) continue;
        const auto id = pool.back();
        if (forecast && agents.missions.at(id).knowledge.policy == WorkPolicy::Initiative &&
            position_idle(id, port, forecast)) {
            forecast = nullptr;
            continue;
        }
        position_idle(id, port, nullptr);
    }
}

bool Frontier::position_idle(std::uint32_t id, const Outpost& port, const Outpost* forecast) {
    auto mission = agents.missions.at(id);
    auto& memory = mission.knowledge;
    const auto* ship = simulation.find_spacecraft(id);
    if (!memory.home || ship->docked() || memory.next_relocation > simulation.tick() ||
        task_sequence == 0x7fffffffU || !ship->warp_available()) return false;
    if (!forecast && mission.assignment.task.reposition) return false;
    const auto available = [&](const Outpost& target) {
        const auto* host = simulation.find_docking_host(target.station);
        return host && agents.depot_available(id, target.depot) &&
            std::ranges::any_of(host->ports, [&](const auto& dock) {
                return !dock.occupied_ship && dock.accepts_length(ship->length);
            });
    };
    const Outpost* target = nullptr;
    auto reason = WorkSource::Home;
    if (forecast) {
        if (forecast->beacon == port.beacon || !available(*forecast)) return false;
        target = forecast;
        reason = WorkSource::Demand;
    } else if (memory.home != port.beacon) {
        const auto home = std::ranges::find(settlements, memory.home, &Outpost::beacon);
        if (home != settlements.end() && available(*home)) target = &*home;
        else {
            reason = WorkSource::Parking;
            for (const auto& candidate : settlements) {
                if (candidate.system == port.system && available(candidate)) {
                    target = &candidate;
                    break;
                }
            }
        }
    }
    if (!target || target == &port) return false;
    memory.next_relocation = simulation.tick() + 60 * travel::ticks_per_second;
    const auto route = simulation.preview_hierarchical_for_ship(id, port.beacon, target->beacon,
        agents.strategic_navigation);
    if (!route.success) return false;
    travel::Resources remaining{ship->fuel_mass, ship->warp_energy_j};
    for (const auto& leg : route.routes.front().legs)
        if (!travel::debit(remaining, travel::conservative_debit(leg.quote.metrics.use))) return false;
    if (remaining.fuel_kg < civilian_rules::service_reserve(*ship) || remaining.energy_j < ship->warp_energy_j * .75) return false;
    CivilianTask task{};
    task.id = ++task_sequence;
    task.role = agents::Role::Cargo;
    task.source = reason;
    task.reposition = true;
    task.pickup = target->beacon;
    task.objectives = {target->beacon};
    return agents.assign(id, std::move(task), port.beacon);
}

} // namespace sim
