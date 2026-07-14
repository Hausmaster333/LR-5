#include "sim/Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sim {

static double warp_preparation_for(const Spacecraft& ship, const Route& route) {
    const double class_factor = ship.spacecraft_class == SpacecraftClass::Interceptor ? 1.0
        : ship.spacecraft_class == SpacecraftClass::MediumCruiser ? 1.7
        : 2.6;
    const double route_factor = std::max(1.0, route.total_estimated_time / 20.0);

    return 5.0 * class_factor * std::sqrt(route_factor);
}

// Строит варианты маршрута от текущего маяка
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

// Запускает выбранный маршрут
WarpCommandResult Simulation::start_warp_route(const Route& route) {
    Spacecraft& ship = active_spacecraft();

    if (!route_is_valid(route)) {
        return {false, "Маршрут повреждён или содержит недоступное ребро"};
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
    const StarSystem* source_system = source_beacon
        ? find_star_system_for_beacon(source_beacon->id)
        : nullptr;

    if (!source_beacon
        || !source_system
        || source_system->id != ship.current_system_id
        || (source_beacon->body.position - ship.body.position).length()
            > source_beacon->activation_radius) {
        return {false, "Корабль вне зоны стартового маяка"};
    }

    ship.warp_drive = {};
    ship.warp_drive.state = WarpState::Preparing;
    ship.warp_drive.route = route;
    ship.warp_drive.preparation_duration = warp_preparation_for(ship, route);

    return {true, {}};
}

// Обновляет варп каждого корабля независимо от активной системы
void Simulation::update_warp_drives(double time_step) {
    for (Spacecraft& ship : spacecraft_list) {
        update_warp_drive(ship, time_step);
    }
}

// Переводит один варп-автомат между фазами
void Simulation::update_warp_drive(Spacecraft& ship, double time_step) {
    WarpDrive& warp = ship.warp_drive;

    if (!warp.active()) {
        return;
    }

    if (!ship.alive() || ship.docked() || !route_is_valid(warp.route)) {
        warp = {};
        return;
    }

    warp.state_timer += time_step;

    if (warp.state == WarpState::Preparing
        && warp.state_timer >= warp.preparation_duration) {
        if (warp.current_route_index >= warp.route.beacon_ids.size()) {
            warp = {};
            return;
        }

        const NavigationBeacon* source = find_beacon(
            warp.route.beacon_ids[warp.current_route_index]
        );
        const StarSystem* source_system = source
            ? find_star_system_for_beacon(source->id)
            : nullptr;

        if (!source
            || !source_system
            || source_system->id != ship.current_system_id
            || (ship.body.position - source->body.position).length()
                > source->activation_radius) {
            warp = {};
            return;
        }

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
        if (warp.current_route_index + 1 < warp.route.beacon_ids.size()) {
            warp.state = WarpState::Preparing;
            warp.state_timer = 0.0;
            return;
        }

        warp = {};
    }
}

// Переносит корабль к следующему маяку маршрута
bool Simulation::execute_warp_segment(Spacecraft& ship) {
    WarpDrive& warp = ship.warp_drive;

    if (warp.current_route_index + 1 >= warp.route.beacon_ids.size()) {
        return false;
    }

    const NavigationBeacon* source = find_beacon(
        warp.route.beacon_ids[warp.current_route_index]
    );
    const NavigationBeacon* target = find_beacon(
        warp.route.beacon_ids[warp.current_route_index + 1]
    );

    if (!source || !target) {
        return false;
    }

    const StarSystem* source_system = find_star_system_for_beacon(source->id);
    const StarSystem* target_system = find_star_system_for_beacon(target->id);
    const Galaxy* source_galaxy = find_galaxy_for_beacon(source->id);
    const Galaxy* target_galaxy = find_galaxy_for_beacon(target->id);

    if (!source_system || !target_system || !source_galaxy || !target_galaxy) {
        return false;
    }

    ship.current_system_id = target_system->id;
    ship.selected_target.reset();

    if (ship.id == active_spacecraft_id) {
        active_star_system_id = target_system->id;
    }

    Vec2 direction = target->body.position - source->body.position;

    if (source_galaxy->id != target_galaxy->id) {
        direction = target_galaxy->universe_position_ly
            - source_galaxy->universe_position_ly;
    } else if (source_system->id != target_system->id) {
        direction = target_system->interstellar_position_ly
            - source_system->interstellar_position_ly;
    }

    direction = direction.length_squared() <= 1e-9
        ? Vec2{1.0, 0.0}
        : direction.normalized();

    ship.previous_position = target->body.position
        + direction * target->safe_exit_radius;
    ship.body.position = ship.previous_position;
    ship.body.velocity = target->body.velocity + direction * 25.0;
    ship.body.angle = angle_of(direction);
    ship.body.clear_accumulators();
    warp.current_route_index++;

    return true;
}

} // namespace sim
