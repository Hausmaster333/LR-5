#include <sim/event_scheduler.hpp>

#include <algorithm>
#include <random>
#include <stdexcept>
#include <vector>

namespace {

void require(bool condition) {
    if (!condition) throw std::runtime_error("event queue disagrees with sorted reference");
}

}

int main() {
    sim::EventScheduler queue;
    std::vector<sim::ScheduledEvent> reference;
    std::mt19937 random(539);
    for (std::uint64_t sequence = 0; sequence < 20'000; ++sequence) {
        const sim::SimTick due = 13 + random() % 57;
        const auto id = static_cast<std::uint32_t>(sequence);
        queue.schedule(13, due, sim::ScheduledKind::TransitExit, id, sequence);
        reference.push_back({due, sequence, sim::ScheduledKind::TransitExit, id, sequence});
    }
    std::stable_sort(reference.begin(), reference.end(), [](const auto& lhs, const auto& rhs) {
        return lhs.due < rhs.due;
    });
    require(!queue.pop_due(12));
    for (const auto& expected : reference) {
        require(queue.next_due() == expected.due);
        const auto event = queue.pop_due(expected.due);
        require(event && event->due == expected.due && event->ship == expected.ship
            && event->sequence == expected.sequence && event->operation == expected.operation);
    }
    require(!queue.next_due() && queue.size() == 0);
    std::vector<sim::ScheduleId> handles;
    for (std::uint64_t i = 0; i < 2048; ++i) {
        handles.push_back(queue.schedule(0, i, sim::ScheduledKind::TransitExit, 1, i));
    }
    for (std::size_t i = 0; i < 2048; ++i) {
        if (i % 7 == 0) continue;
        require(queue.cancel(handles[i]));
        require(!queue.cancel(handles[i]));
    }
    require(queue.stored_size() < 1024);
    for (std::uint64_t i = 0; i < 2048; i += 7) {
        const auto event = queue.pop_due(i);
        require(event && event->operation == i);
    }
    try {
        queue.schedule(2, 1, sim::ScheduledKind::TransitExit, 1, 1);
    } catch (const std::invalid_argument&) {
        require(queue.size() == 0);
        return 0;
    }
    return 1;
}
