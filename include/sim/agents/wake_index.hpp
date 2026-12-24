#pragma once

#include "sim/event_scheduler.hpp"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <set>
#include <utility>
#include <vector>

namespace sim::detail {

// Индекс производный: владельцами миссии и разрешения всё ещё остаются runtime и ledger.
class WakeIndex {
    public:
        void awaken(std::uint32_t ship) {
            ready.insert(ship); // Если выделение памяти не удалось, старый срок ещё существует.
            remove_deadline(ship);
        }

        void defer(std::uint32_t ship, SimTick deadline) {
            const auto old = by_ship.find(ship);
            if (old != by_ship.end() && old->second == deadline) return;
            by_deadline.emplace(deadline, ship);
            if (old != by_ship.end()) {
                by_deadline.erase({old->second, ship});
                old->second = deadline;
            } else {
                try {
                    by_ship.emplace(ship, deadline);
                } catch (...) {
                    by_deadline.erase({deadline, ship});
                    throw;
                }
            }
            ready.erase(ship);
        }

        void erase(std::uint32_t ship) noexcept {
            ready.erase(ship);
            remove_deadline(ship);
        }

        void activate_due(SimTick tick) {
            while (!by_deadline.empty() && by_deadline.begin()->first <= tick)
                awaken(by_deadline.begin()->second);
        }

        void copy_ready(std::vector<std::uint32_t>& into) const {
            into.assign(ready.begin(), ready.end());
        }

        [[nodiscard]] std::size_t deferred() const noexcept { return by_ship.size(); }
        [[nodiscard]] bool contains(std::uint32_t ship) const {
            return ready.contains(ship) || by_ship.contains(ship);
        }

    private:
        void remove_deadline(std::uint32_t ship) noexcept {
            if (const auto deadline = by_ship.find(ship); deadline != by_ship.end()) {
                by_deadline.erase({deadline->second, ship});
                by_ship.erase(deadline);
            }
        }

        std::set<std::uint32_t> ready;
        std::set<std::pair<SimTick, std::uint32_t>> by_deadline;
        std::unordered_map<std::uint32_t, SimTick> by_ship;
};

} // namespace sim::detail
