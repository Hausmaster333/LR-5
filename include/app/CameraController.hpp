#pragma once

#include "sim/Vec2.hpp"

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
    std::optional<std::uint32_t> followed_missile;

    void follow_ship(const sim::Vec2& ship_position) {
        mode = CameraMode::FollowShip;
        followed_missile.reset();
        position = ship_position;
    }

    void enter_free_mode() {
        mode = CameraMode::Free;
        followed_missile.reset();
    }

    void follow_missile(
        std::uint32_t missile_id,
        const sim::Vec2& missile_position
    ) {
        mode = CameraMode::FollowMissile;
        followed_missile = missile_id;
        position = missile_position;
    }

    void follow_station(const sim::Vec2& station_position) {
        mode = CameraMode::FollowStation;
        followed_missile.reset();
        position = station_position;
    }

    void show_strategic_map(const sim::Vec2& map_center) {
        mode = CameraMode::StrategicMap;
        followed_missile.reset();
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
