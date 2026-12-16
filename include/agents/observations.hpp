#pragma once

#include <spatial/index.hpp>

#include <algorithm>
#include <cstdint>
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

class ObservationFrame {
    private:
        std::map<std::uint32_t, spatial::KdTree> trees;
        std::map<std::uint32_t, Contact> contacts;

    public:
        explicit ObservationFrame(const std::vector<Contact>& present) {
            std::map<std::uint32_t, std::vector<spatial::Item>> by_scene;
            for (const auto& contact : present) {
                if (!contacts.try_emplace(contact.id, contact).second) {
                    throw std::invalid_argument("duplicate observation contact");
                }
                by_scene[contact.scene].push_back({contact.id, contact.position});
            }
            for (auto& [scene, items] : by_scene) {
                trees.try_emplace(scene, std::move(items));
            }
        }

        std::vector<Contact> sense(const OwnState& own, double radius) const {
            std::vector<Contact> result;
            if (!own.scene) {
                return result;
            }
            const auto tree = trees.find(*own.scene);
            if (tree == trees.end()) {
                return result;
            }
            for (const auto& hit : tree->second.query_radius(own.position, radius)) {
                if (hit.id != own.ship) {
                    result.push_back(contacts.at(hit.id));
                }
            }
            std::sort(result.begin(), result.end(), [](const Contact& left, const Contact& right) {
                return left.id < right.id;
            });
            return result;
        }
};

}
