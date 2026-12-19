#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

#include "travel/model.hpp"

namespace sim {

using SimTick = travel::Tick;
using ScheduleId = std::uint64_t;

enum class ScheduledKind {
    TransitExit
};

struct ScheduledEvent {
    SimTick due;
    ScheduleId sequence;
    ScheduledKind kind;
    std::uint32_t ship;
    std::uint64_t operation;
};

class EventScheduler {
    private:
        struct Later {
            bool operator()(const ScheduledEvent& lhs, const ScheduledEvent& rhs) const noexcept {
                if (lhs.due != rhs.due) return lhs.due > rhs.due;
                return lhs.sequence > rhs.sequence;
            }
        };

        std::vector<ScheduledEvent> pending;
        // Handle очереди, не разрешение отменить уже принятый предметный эффект.
        std::set<ScheduleId> live;
        ScheduleId sequence{};

        void discard_cancelled_head() {
            while (!pending.empty() && !live.contains(pending.front().sequence)) {
                std::pop_heap(pending.begin(), pending.end(), Later{});
                pending.pop_back();
            }
        }

    public:
        ScheduleId schedule(SimTick now, SimTick due, ScheduledKind kind, std::uint32_t ship,
                            std::uint64_t operation) {
            if (due < now) throw std::invalid_argument("event deadline precedes simulation time");
            if (sequence == std::numeric_limits<ScheduleId>::max()) {
                throw std::overflow_error("simulation event sequence exhausted");
            }
            const auto id = sequence;
            live.insert(id);
            try {
                pending.push_back({due, id, kind, ship, operation});
            } catch (...) {
                live.erase(id);
                throw;
            }
            std::push_heap(pending.begin(), pending.end(), Later{});
            ++sequence;
            return id;
        }

        bool cancel(ScheduleId id) {
            if (!live.erase(id)) return false;
            // Порог ограничивает память; пересборка не меняет порядок выдачи.
            if (pending.size() >= 64 && pending.size() - live.size() > live.size()) {
                std::erase_if(pending, [&](const auto& event) { return !live.contains(event.sequence); });
                std::make_heap(pending.begin(), pending.end(), Later{});
            }
            return true;
        }

        std::optional<SimTick> next_due() {
            discard_cancelled_head();
            if (pending.empty()) return std::nullopt;
            return pending.front().due;
        }

        std::optional<ScheduledEvent> pop_due(SimTick now) {
            const auto deadline = next_due();
            if (!deadline || *deadline > now) return std::nullopt;
            std::pop_heap(pending.begin(), pending.end(), Later{});
            const auto result = pending.back();
            pending.pop_back();
            live.erase(result.sequence);
            return result;
        }

        std::size_t size() const noexcept { return live.size(); }
        std::size_t stored_size() const noexcept { return pending.size(); }
};

}
