#pragma once

#include <spatial/index.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cmath>
#include <limits>
#include <unordered_map>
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
    std::size_t visible{}; // Включает корабли, пропущенные в компактном списке.
};

enum class ContactDetail {
    Full,
    CountShips
};

class ObservationFrame {
    private:
        struct Scene {
            bool invalid{};
            std::vector<Contact> contacts;
            std::optional<spatial::KdTree> tree;
        };

        std::unordered_map<std::uint32_t, Scene> scenes;

        static spatial::Point index_point(spatial::Point meters) noexcept {
            return {meters.x / 1000.0, meters.y / 1000.0};
        }

    public:
        explicit ObservationFrame(const std::vector<Contact>& present) {
            std::vector<std::uint32_t> ids;
            ids.reserve(present.size());
            for (const auto& contact : present) {
                ids.push_back(contact.id);
                auto& scene = scenes[contact.scene];
                if (spatial::valid(index_point(contact.position))) scene.contacts.push_back(contact);
                else scene.invalid = true;
            }
            std::ranges::sort(ids);
            if (std::adjacent_find(ids.begin(), ids.end()) != ids.end())
                throw std::invalid_argument("duplicate observation contact");

            // Внутренний ID точки адресует контакт внутри неизменяемого кадра.
            constexpr std::size_t linear_limit = 512;
            for (auto& [id, scene] : scenes) {
                if (scene.invalid || scene.contacts.size() <= linear_limit) continue;
                std::vector<spatial::Item> items;
                items.reserve(scene.contacts.size());
                for (const auto& contact : scene.contacts)
                    items.push_back({static_cast<spatial::Id>(items.size()), index_point(contact.position)});
                scene.tree.emplace(std::move(items));
            }
        }

        ObservationResult sense_checked(const OwnState& own, double radius_m,
            ContactDetail detail = ContactDetail::Full) const {
            if (!own.scene) return {};
            const auto center = index_point(own.position);
            const auto radius = radius_m / 1000.0;
            if (!spatial::valid(center) || !std::isfinite(radius) || radius_m < 0 || radius > 2.0e12)
                return {ObservationStatus::InvalidObserver, {}};
            const auto found = scenes.find(*own.scene);
            if (found == scenes.end()) return {};
            const auto& scene = found->second;
            if (scene.invalid) return {ObservationStatus::InvalidContact, {}};

            ObservationResult result;
            const auto inspect = [&](const Contact& contact) {
                if (contact.id == own.ship) return;
                const auto dx = std::abs(own.position.x - contact.position.x);
                const auto dy = std::abs(own.position.y - contact.position.y);
                if (dx > radius_m || dy > radius_m) return;
                // Внутренний квадрат полностью виден. На границе сохраняем проверку в метрах.
                if ((dx > radius_m * 0.5 || dy > radius_m * 0.5) && std::hypot(dx, dy) > radius_m) return;
                ++result.visible;
                if (detail == ContactDetail::Full || contact.kind != ContactKind::Ship)
                    result.contacts.push_back(contact);
            };
            if (scene.tree) {
                const auto margin = 8 * std::numeric_limits<double>::epsilon() *
                    std::max({1.0, std::abs(center.x), std::abs(center.y), radius});
                const auto extent = radius + margin;
                scene.tree->visit_aabb({{center.x - extent, center.y - extent},
                    {center.x + extent, center.y + extent}},
                    [&](spatial::Item hit) { inspect(scene.contacts[hit.id]); });
            } else {
                for (const auto& contact : scene.contacts) inspect(contact);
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
