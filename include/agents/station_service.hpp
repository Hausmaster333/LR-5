#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <limits>
#include <optional>
#include <vector>

namespace agents {

enum class ServiceKind {
    Refuel,
    Repair
};

enum class ServiceStatus {
    Queued,
    Reserved,
    Completed,
    Unavailable,
    Cancelled
};

struct ServiceRequest {
    std::uint64_t id;
    std::uint32_t ship;
    ServiceKind kind;
    std::uint64_t minimum;
    std::uint64_t desired;
    std::uint64_t deadline;
};

struct ServiceResult {
    ServiceStatus status;
    std::uint64_t amount{};
};

class StationService {
    private:
        struct Ticket {
            ServiceRequest request;
            ServiceResult result;
        };

        std::uint64_t fuel;
        std::uint64_t repairs;
        bool fuel_enabled{true};
        bool repair_enabled{true};
        std::map<std::uint64_t, Ticket> tickets;
        std::deque<std::uint64_t> queue;
        std::optional<std::uint64_t> dock;

        std::uint64_t& stock(ServiceKind kind) noexcept {
            return kind == ServiceKind::Refuel ? fuel : repairs;
        }

    public:
        std::uint64_t remaining(ServiceKind kind) const noexcept {
            return kind == ServiceKind::Refuel ? fuel : repairs;
        }

        bool service_available(ServiceKind kind) const noexcept {
            return kind == ServiceKind::Refuel ? fuel_enabled && fuel > 0 : repair_enabled && repairs > 0;
        }

        void set_enabled(ServiceKind kind, bool enabled) noexcept {
            (kind == ServiceKind::Refuel ? fuel_enabled : repair_enabled) = enabled;
        }

        StationService(std::uint64_t fuel_stock, std::uint64_t repair_stock)
            : fuel(fuel_stock), repairs(repair_stock) {}

        bool enqueue(ServiceRequest request) {
            if (request.minimum == 0 || request.minimum > request.desired ||
                tickets.contains(request.id)) {
                return false;
            }
            const auto reserved = dock && tickets.at(*dock).request.ship == request.ship;
            const auto queued = std::any_of(queue.begin(), queue.end(), [&](auto id) {
                const auto& ticket = tickets.at(id);
                return ticket.result.status == ServiceStatus::Queued &&
                    ticket.request.ship == request.ship;
            });
            if (reserved || queued) {
                return false;
            }
            queue.push_back(request.id);
            try {
                tickets.emplace(request.id, Ticket{request, {ServiceStatus::Queued}});
            } catch (...) {
                queue.pop_back();
                throw;
            }
            return true;
        }

        void advance(std::uint64_t now) {
            advance(now, [](const ServiceRequest&) { return true; });
        }

        void advance(std::uint64_t now, const std::function<bool(const ServiceRequest&)>& dock_available) {
            if (dock && tickets.at(*dock).request.deadline <= now) {
                cancel(*dock);
            }
            for (auto id : queue) {
                auto& ticket = tickets.at(id);
                if (ticket.result.status == ServiceStatus::Queued && ticket.request.deadline <= now) {
                    ticket.result = {ServiceStatus::Cancelled};
                }
            }
            if (dock) {
                return;
            }
            while (!queue.empty()) {
                const auto id = queue.front();
                auto& ticket = tickets.at(id);
                if (ticket.result.status != ServiceStatus::Queued) {
                    queue.pop_front();
                    continue;
                }
                const auto amount = service_available(ticket.request.kind)
                    ? std::min(stock(ticket.request.kind), ticket.request.desired) : 0U;
                if (amount < ticket.request.minimum) {
                    ticket.result = {ServiceStatus::Unavailable};
                    queue.pop_front();
                    continue;
                }
                if (!dock_available(ticket.request)) {
                    return;
                }
                queue.pop_front();
                ticket.result = {ServiceStatus::Reserved, amount};
                dock = id;
                return;
            }
        }

        bool cancel(std::uint64_t id) {
            const auto found = tickets.find(id);
            if (found == tickets.end() || (found->second.result.status != ServiceStatus::Queued &&
                found->second.result.status != ServiceStatus::Reserved)) {
                return false;
            }
            found->second.result = {ServiceStatus::Cancelled};
            if (dock == id) {
                dock.reset();
            }
            return true;
        }

        // Вызывается после проверки, что соответствующий корабль физически в доке.
        std::optional<std::uint64_t> complete(std::uint64_t id, std::uint32_t ship, std::uint64_t now,
            std::uint64_t maximum = std::numeric_limits<std::uint64_t>::max()) {
            if (dock != id) {
                return std::nullopt;
            }
            auto& ticket = tickets.at(id);
            if (ticket.request.ship != ship) {
                return std::nullopt;
            }
            if (ticket.request.deadline <= now || !service_available(ticket.request.kind)) {
                cancel(id);
                return std::nullopt;
            }
            const auto amount = std::min(ticket.result.amount, maximum);
            if (!amount) {
                cancel(id);
                return std::nullopt;
            }
            stock(ticket.request.kind) -= amount;
            ticket.result = {ServiceStatus::Completed, amount};
            dock.reset();
            return amount;
        }

        // Клиент подтвердил терминальный результат. Активную бронь удалять нельзя.
        bool acknowledge(std::uint64_t id) {
            const auto found = tickets.find(id);
            if (found == tickets.end() || found->second.result.status == ServiceStatus::Queued ||
                found->second.result.status == ServiceStatus::Reserved) return false;
            if (found->second.result.status == ServiceStatus::Cancelled) std::erase(queue, id);
            tickets.erase(found);
            return true;
        }

        std::optional<ServiceResult> result(std::uint64_t id) const {
            const auto found = tickets.find(id);
            return found == tickets.end() ? std::nullopt : std::optional{found->second.result};
        }
};

}
