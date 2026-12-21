#pragma once

#include <agents/control.hpp>
#include <agents/decision.hpp>
#include <agents/execution.hpp>
#include <agents/knowledge.hpp>

#include <ecs/ecs.hpp>

#include <algorithm>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

namespace agents {

enum class Role {
    Cargo,
    Scout
};

struct AgentRecord {
    std::uint32_t ship;
    Role role;
    std::optional<std::uint32_t> scene;
    ControlOwnership control;
    NavigationKnowledge navigation;
    PlanExecution plan;
    PlanningRetry retry;
    std::optional<std::uint32_t> goal;
    std::optional<search::SearchStatus> last_plan_status{};
    GoalStatus goal_status{GoalStatus::Idle};
};

class AgentRoster {
    private:
        ecs::Registry registry;
        std::map<std::uint32_t, ecs::Entity> by_ship;
        std::multimap<std::uint32_t, std::uint32_t> by_scene;

        void erase_location(std::uint32_t ship, std::optional<std::uint32_t> scene) {
            if (!scene) {
                return;
            }
            const auto [first, last] = by_scene.equal_range(*scene);
            for (auto it = first; it != last; ++it) {
                if (it->second == ship) {
                    by_scene.erase(it);
                    return;
                }
            }
        }

    public:
        AgentRecord* find(std::uint32_t ship) noexcept {
            const auto found = by_ship.find(ship);
            return found == by_ship.end() ? nullptr : registry.try_get<AgentRecord>(found->second);
        }

        const AgentRecord* find(std::uint32_t ship) const noexcept {
            const auto found = by_ship.find(ship);
            return found == by_ship.end() ? nullptr : registry.try_get<AgentRecord>(found->second);
        }

        bool add(std::uint32_t ship, Role role, std::optional<std::uint32_t> scene) {
            if (by_ship.contains(ship)) {
                return false;
            }
            const auto entity = registry.create();
            try {
                registry.emplace<AgentRecord>(entity, AgentRecord{
                    ship, role, scene, ControlOwnership{}, {}, {}, {}, {}
                });
                by_ship.emplace(ship, entity);
                if (scene) {
                    by_scene.emplace(*scene, ship);
                }
            } catch (...) {
                by_ship.erase(ship);
                registry.destroy(entity);
                throw;
            }
            return true;
        }

        bool erase(std::uint32_t ship) {
            const auto found = by_ship.find(ship);
            if (found == by_ship.end()) {
                return false;
            }
            erase_location(ship, registry.get<AgentRecord>(found->second).scene);
            registry.destroy(found->second);
            by_ship.erase(found);
            return true;
        }

        bool enter_scene(std::uint32_t ship, std::optional<std::uint32_t> scene) {
            auto* record = find(ship);
            if (!record) {
                return false;
            }
            if (record->scene == scene) {
                return true;
            }
            if (scene) {
                by_scene.emplace(*scene, ship);
            }
            erase_location(ship, record->scene);
            record->scene = scene;
            return true;
        }

        std::vector<std::uint32_t> in_scene(std::uint32_t scene) const {
            std::vector<std::uint32_t> result;
            const auto [first, last] = by_scene.equal_range(scene);
            for (auto it = first; it != last; ++it) {
                result.push_back(it->second);
            }
            std::sort(result.begin(), result.end());
            return result;
        }

        // Диагностический полный обход: не входит в горячий цикл.
        [[nodiscard]] bool indexes_consistent() const {
            std::size_t placed = 0;
            for (const auto& [ship, entity] : by_ship) {
                const auto* record = registry.try_get<AgentRecord>(entity);
                if (!record || record->ship != ship) return false;
                if (record->scene) {
                    const auto [first, last] = by_scene.equal_range(*record->scene);
                    if (std::count_if(first, last, [ship](const auto& entry) {
                            return entry.second == ship;
                        }) != 1) return false;
                    ++placed;
                }
            }
            return placed == by_scene.size();
        }

        std::vector<std::uint32_t> ordered_ships() const {
            std::vector<std::uint32_t> result;
            result.reserve(by_ship.size());
            for (const auto& [ship, entity] : by_ship) {
                result.push_back(ship);
            }
            return result;
        }
};

}
