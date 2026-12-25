#pragma once

#include "sim/physics/vec2.hpp"
#include "agents/goap.hpp"
#include <string>
#include "sim/navigation/warp_drive.hpp"
#include "sim/world/star_system.hpp"

#include <algorithm>
#include <cstddef>
#include <numeric>
#include <span>
#include <utility>
#include <vector>

namespace agents { enum class Role; }
namespace sim { struct AgentActivity; enum class CargoPhase; struct StationDecision; struct CivilianInspection; class Simulation; struct WarpExecution; }

namespace app {

const char* role_name(agents::Role role);
const char* decision_label(const sim::AgentActivity& agent);
std::pair<std::string, std::string> transit_points(const sim::Simulation& world, const sim::WarpExecution& warp);
std::string station_action(const sim::StationDecision& decision, bool awaiting_delivery = false);
const char* action_label(agents::ActionKind action);
const char* active_action_label(agents::ActionKind action, sim::CargoPhase phase);
std::string observed_action(const sim::CivilianInspection& record);

struct MapTransform {
    sim::Vec2 centre;
    sim::Vec2 screen_centre;
    double zoom;

    [[nodiscard]] sim::Vec2 to_screen(sim::Vec2 point) const {
        return {screen_centre.x + (point.x - centre.x) * zoom,
                screen_centre.y - (point.y - centre.y) * zoom};
    }

    [[nodiscard]] sim::Vec2 to_world(sim::Vec2 point) const {
        return {centre.x + (point.x - screen_centre.x) / zoom,
                centre.y - (point.y - screen_centre.y) / zoom};
    }

    [[nodiscard]] MapTransform zoom_about(sim::Vec2 point, double factor, double lower, double upper) const {
        const auto anchor = to_world(point);
        auto result = *this;
        result.zoom = std::clamp(zoom * factor, lower, upper);
        result.centre = {};
        result.centre = anchor - result.to_world(point);
        return result;
    }
};

inline sim::Vec2 system_map_origin(const auto& bodies) {
    const auto root = std::ranges::find_if(bodies, [](const auto& body) {
        return !body.parent_body_id;
    });
    return root == std::ranges::end(bodies) ? sim::Vec2{} : root->body.position;
}

inline sim::Vec2 system_map_origin(std::span<const sim::CelestialBody> bodies) {
    return system_map_origin<std::span<const sim::CelestialBody>>(bodies);
}

inline bool better_map_focus(double distance, double limit, std::uint32_t id, std::uint32_t chosen) {
    return distance >= 0.0 && distance <= limit &&
        (chosen == 0 || distance < limit || id < chosen);
}

struct LabelBox {
    double left;
    double top;
    double width;
    double height;
    int priority;
};

inline std::vector<std::size_t> visible_labels(std::span<const LabelBox> boxes, double padding) {
    std::vector<std::size_t> order(boxes.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](auto a, auto b) {
        return boxes[a].priority > boxes[b].priority;
    });
    std::vector<std::size_t> result;
    for (auto index : order) {
        const auto& box = boxes[index];
        const auto overlaps = [&](auto prior) {
            const auto& used = boxes[prior];
            return box.left < used.left + used.width + padding &&
                used.left - padding < box.left + box.width &&
                box.top < used.top + used.height + padding &&
                used.top - padding < box.top + box.height;
        };
        if (std::ranges::none_of(result, overlaps)) result.push_back(index);
    }
    return result;
}

struct WarpPresentation {
    sim::WarpState phase;
    sim::WarpIssue issue;
    double progress;
    bool has_progress;
    bool remote() const noexcept { return phase == sim::WarpState::Transit; }
    bool waiting_exit() const noexcept { return issue == sim::WarpIssue::WaitingExit; }
};

inline WarpPresentation warp_presentation(const auto& warp, const auto& settings, double transit_progress) {
    double duration = 0.0;
    switch (warp.state) {
        case sim::WarpState::Preparing: duration = warp.preparation_duration; break;
        case sim::WarpState::Opening: duration = settings.opening_duration; break;
        case sim::WarpState::Transit: duration = warp.transit_duration; break;
        case sim::WarpState::Exiting: duration = settings.exit_duration; break;
        case sim::WarpState::Cooldown: duration = settings.cooldown_duration; break;
        case sim::WarpState::Idle: break;
    }
    return {warp.state, warp.issue, warp.state == sim::WarpState::Transit
        ? transit_progress
        : duration > 0.0 ? std::clamp(warp.state_timer / duration, 0.0, 1.0) : 0.0, duration > 0.0};
}

inline WarpPresentation warp_presentation(const auto& warp, travel::Tick tick) {
    if constexpr (requires { warp.execution; })
        return warp_presentation(warp.execution, warp.settings, warp.transit_progress_at(tick));
    else
        return warp_presentation(warp, warp, warp.transit_progress_at(tick));
}

} // namespace app
