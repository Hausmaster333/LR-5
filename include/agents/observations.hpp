#pragma once

#include <spatial/index.hpp>

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <limits>
#include <set>
#include <map>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace agents {

enum class ContactKind {
    Ship,
    Station,
    Asteroid,
    Beacon
};

struct Contact {
    std::uint32_t id;
    std::uint32_t scene;
    spatial::Point position;
    ContactKind kind;
};

struct OwnState {
    std::uint32_t ship;
    std::optional<std::uint32_t> scene;
    spatial::Point position;
    double fuel_kg;
    double energy_j;
    double integrity;
    bool engines_available;
    std::uint32_t active_task;
};

enum class ObservationStatus {
    Valid,
    InvalidObserver,
    InvalidContact
};

struct ObservationResult {
    ObservationStatus status = ObservationStatus::Valid;
    std::vector<Contact> contacts;
};

class ObservationFrame {
    private:
        std::map<std::uint32_t, spatial::KdTree> trees;
        std::map<std::uint32_t, Contact> contacts;
        std::set<std::uint32_t> invalid_scenes;

        static spatial::Point index_point(spatial::Point meters) noexcept {
            return {meters.x / 1000.0, meters.y / 1000.0};
        }

    public:
        explicit ObservationFrame(const std::vector<Contact>& present) {
            std::map<std::uint32_t, std::vector<spatial::Item>> by_scene;
            for (const auto& contact : present) {
                if (!contacts.try_emplace(contact.id, contact).second) {
                    throw std::invalid_argument("duplicate observation contact");
                }
                const auto point = index_point(contact.position);
                if (spatial::valid(point)) by_scene[contact.scene].push_back({contact.id, point});
                else invalid_scenes.insert(contact.scene);
            }
            for (auto& [scene, items] : by_scene) {
                trees.try_emplace(scene, std::move(items));
            }
        }

        ObservationResult sense_checked(const OwnState& own, double radius_m) const {
            if (!own.scene) return {};
            const auto center = index_point(own.position);
            const auto radius = radius_m / 1000.0;
            if (!spatial::valid(center) || !std::isfinite(radius) || radius < 0 || radius > 2.0e12)
                return {ObservationStatus::InvalidObserver, {}};
            if (invalid_scenes.contains(*own.scene)) return {ObservationStatus::InvalidContact, {}};
            const auto tree = trees.find(*own.scene);
            if (tree == trees.end()) return {};

            // Индекс только предварительно отбирает точки; точная граница — в метрах.
            const auto margin = 8 * std::numeric_limits<double>::epsilon() *
                std::max({1.0, std::abs(center.x), std::abs(center.y), radius});
            ObservationResult result;
            const auto extent = radius + margin;
            for (const auto& hit : tree->second.query_aabb({{center.x - extent, center.y - extent},
                                                           {center.x + extent, center.y + extent}})) {
                const auto& contact = contacts.at(hit.id);
                if (hit.id != own.ship && std::hypot(own.position.x - contact.position.x,
                        own.position.y - contact.position.y) <= radius_m) result.contacts.push_back(contact);
            }
            std::ranges::sort(result.contacts, {}, &Contact::id);
            return result;
        }

        std::vector<Contact> sense(const OwnState& own, double radius_m) const {
            auto result = sense_checked(own, radius_m);
            if (result.status != ObservationStatus::Valid) throw std::invalid_argument("invalid observation scene");
            return std::move(result.contacts);
        }
};

}
