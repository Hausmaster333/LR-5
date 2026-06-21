#pragma once

#include "sim/Simulation.hpp"

#include <optional>

namespace app {

enum class CameraMode { FollowShip, Free, FollowMissile };

struct CameraController {
    CameraMode mode{CameraMode::FollowShip};
    sim::Vec2 position{};
    std::optional<sim::EntityId> followedMissile;

    void followShip(const sim::Vec2& shipPosition) {
        mode = CameraMode::FollowShip;
        followedMissile.reset();
        position = shipPosition;
    }

    void enterFreeMode() {
        mode = CameraMode::Free;
        followedMissile.reset();
    }

    void followMissile(sim::EntityId id, const sim::Vec2& missilePosition) {
        mode = CameraMode::FollowMissile;
        followedMissile = id;
        position = missilePosition;
    }

    // Returns true only when a followed missile has disappeared.
    bool updateTrackedPosition(const sim::Vec2& shipPosition,
                               const std::optional<sim::Vec2>& missilePosition) {
        if (mode == CameraMode::FollowShip) {
            position = shipPosition;
        } else if (mode == CameraMode::FollowMissile) {
            if (missilePosition) {
                position = *missilePosition;
            } else {
                enterFreeMode();
                return true;
            }
        }
        return false;
    }
};

} // namespace app
