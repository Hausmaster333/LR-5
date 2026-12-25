#pragma once

#include "sim/physics/vec2.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

enum class CameraMode {
    FollowShip,
    Free,
    FollowMissile,
    FollowStation,
    StrategicMap
};

struct CameraController {
    CameraMode mode{CameraMode::FollowShip};
    sim::Vec2 position{};
    std::uint32_t viewed_system_id{0};
    std::optional<std::uint32_t> followed_missile;
    std::optional<std::uint32_t> followed_station;

    static constexpr double minimum_zoom = 5.0e-11;
    static constexpr double maximum_zoom = 60.0;
    double zoom{1.0};
    double zoom_remaining{};

    void request_zoom(double impulse) {
        if (impulse * zoom_remaining < 0) zoom_remaining = 0;
        zoom_remaining = std::clamp(zoom_remaining + impulse, -8.0, 8.0);
    }

    double consume_zoom(double dt) {
        const double step = std::abs(zoom_remaining) < 0.001 ? zoom_remaining
            : zoom_remaining * -std::expm1(-14.0 * std::clamp(dt, 0.0, 0.05));
        zoom_remaining -= step;
        return std::exp(step);
    }

    void follow_ship(
        std::uint32_t system_id,
        const sim::Vec2& ship_position
    ) {
        mode = CameraMode::FollowShip;
        viewed_system_id = system_id;
        followed_missile.reset();
        followed_station.reset();
        position = ship_position;
    }

    void enter_free_mode() {
        mode = CameraMode::Free;
        followed_missile.reset();
        followed_station.reset();
    }

    void follow_missile(
        std::uint32_t missile_id,
        std::uint32_t system_id,
        const sim::Vec2& missile_position
    ) {
        mode = CameraMode::FollowMissile;
        viewed_system_id = system_id;
        followed_missile = missile_id;
        followed_station.reset();
        position = missile_position;
    }

    void follow_station(
        std::uint32_t station_id,
        std::uint32_t system_id,
        const sim::Vec2& station_position
    ) {
        mode = CameraMode::FollowStation;
        viewed_system_id = system_id;
        followed_missile.reset();
        followed_station = station_id;
        position = station_position;
    }

    void show_strategic_map(const sim::Vec2& map_center) {
        mode = CameraMode::StrategicMap;
        followed_missile.reset();
        followed_station.reset();
        position = map_center;
    }

    // Возвращает true только в момент исчезновения отслеживаемой ракеты.
    bool update_tracked_position(
        const sim::Vec2& ship_position,
        const std::optional<sim::Vec2>& missile_position,
        const std::optional<sim::Vec2>& station_position = std::nullopt
    ) {
        if (mode == CameraMode::FollowShip) {
            position = ship_position;
        } else if (mode == CameraMode::FollowStation && station_position) {
            position = *station_position;
        } else if (mode == CameraMode::FollowMissile) {
            if (missile_position) {
                position = *missile_position;
            } else {
                enter_free_mode();
                return true;
            }
        }

        return false;
    }
};
