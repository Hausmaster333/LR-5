#pragma once

#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <factions/model.hpp>

namespace sim {

enum class DeliveryStatus {
    Queued,
    Denied,
    Reserved,
    InCargo,
    Delivered,
    Cancelled,
    Lost
};

enum class CargoKind {
    Materials,
    Propellant,
    EnergyCells,
    RepairSupplies
};

struct Depot {
    std::uint64_t stock{};
    std::uint64_t capacity{};
    std::uint64_t reserved_out{};
    std::uint64_t reserved_in{};
    std::uint64_t desired{};
    CargoKind kind{CargoKind::Materials};
    std::uint64_t supplied{};
    std::uint64_t consumed{};

    std::uint64_t shortage() const noexcept {
        const auto assigned = stock + reserved_in;
        return assigned < desired ? desired - assigned : 0;
    }
};

struct DeliveryOrder {
    std::uint64_t id;
    std::uint32_t ship;
    std::uint32_t source;
    std::uint32_t destination;
    std::uint64_t amount;
    std::optional<factions::FactionId> authority;
    DeliveryStatus status{DeliveryStatus::Queued};
    std::string reason;
};

class LogisticsLedger {
    private:
        std::map<std::uint32_t, Depot> inventory;
        std::map<std::uint64_t, DeliveryOrder> orders;
        std::map<std::uint32_t, std::uint64_t> committed_ships;
        std::uint64_t sequence{};
        std::uint64_t lost_lots{};

    public:
        bool add(std::uint32_t beacon, std::uint64_t stock, std::uint64_t capacity, std::uint64_t desired,
                 CargoKind kind = CargoKind::Materials) {
            return beacon && capacity && stock <= capacity && desired <= capacity &&
                inventory.emplace(beacon, Depot{stock, capacity, 0, 0, desired, kind}).second;
        }

        bool supply(std::uint32_t beacon, std::uint64_t amount) {
            const auto found = inventory.find(beacon);
            if (found == inventory.end() || !amount) return false;
            auto& d = found->second;
            if (amount > d.capacity - d.stock - d.reserved_in ||
                amount > std::numeric_limits<std::uint64_t>::max() - d.supplied) return false;
            d.stock += amount;
            d.supplied += amount;
            return true;
        }

        bool consume(std::uint32_t beacon, std::uint64_t amount) {
            const auto found = inventory.find(beacon);
            if (found == inventory.end() || !amount) return false;
            auto& d = found->second;
            if (amount > d.stock - d.reserved_out ||
                amount > std::numeric_limits<std::uint64_t>::max() - d.consumed) return false;
            d.stock -= amount;
            d.consumed += amount;
            return true;
        }

        const std::map<std::uint32_t, Depot>& depots() const noexcept { return inventory; }
        std::uint64_t lost() const noexcept { return lost_lots; }
        bool busy(std::uint32_t ship) const noexcept { return committed_ships.contains(ship); }

        const DeliveryOrder* get(std::uint64_t id) const noexcept {
            const auto found = orders.find(id);
            return found == orders.end() ? nullptr : &found->second;
        }

        std::uint64_t submit(std::uint32_t ship, std::uint32_t source, std::uint32_t destination,
                             std::uint64_t amount, std::optional<factions::FactionId> authority) {
            if (sequence >= std::numeric_limits<std::uint32_t>::max() - 0x80000000ULL) {
                throw std::overflow_error("strategy order identity exhausted");
            }
            const auto id = sequence + 1;
            orders.emplace(id, DeliveryOrder{id, ship, source, destination, amount, authority,
                                             DeliveryStatus::Queued, {}});
            sequence = id;
            return id;
        }

        void deny(std::uint64_t id, std::string reason) {
            auto& order = orders.at(id);
            if (order.status != DeliveryStatus::Queued) return;
            order.reason = std::move(reason);
            order.status = DeliveryStatus::Denied;
        }

        void wait_reason(std::uint64_t id, std::string reason) {
            auto& order = orders.at(id);
            if (order.status == DeliveryStatus::Reserved || order.status == DeliveryStatus::InCargo)
                order.reason = std::move(reason);
        }

        bool reserve(std::uint64_t id) {
            auto& order = orders.at(id);
            const auto source = inventory.find(order.source);
            const auto target = inventory.find(order.destination);
            if (order.status != DeliveryStatus::Queued || source == inventory.end() ||
                target == inventory.end() || source == target || !order.amount ||
                source->second.kind != target->second.kind ||
                order.amount > source->second.stock - source->second.reserved_out ||
                order.amount > target->second.capacity - target->second.stock - target->second.reserved_in ||
                busy(order.ship)) return false;
            committed_ships.emplace(order.ship, id);
            source->second.reserved_out += order.amount;
            target->second.reserved_in += order.amount;
            order.status = DeliveryStatus::Reserved;
            return true;
        }

        bool load(std::uint64_t id, std::uint32_t ship, std::uint32_t at) {
            auto& order = orders.at(id);
            if (order.status != DeliveryStatus::Reserved || order.ship != ship || order.source != at) return false;
            auto& depot = inventory.at(order.source);
            depot.reserved_out -= order.amount;
            depot.stock -= order.amount;
            order.status = DeliveryStatus::InCargo;
            order.reason.clear();
            return true;
        }

        bool deliver(std::uint64_t id, std::uint32_t ship, std::uint32_t at) {
            auto& order = orders.at(id);
            if (order.status != DeliveryStatus::InCargo || order.ship != ship || order.destination != at) return false;
            auto& depot = inventory.at(order.destination);
            depot.reserved_in -= order.amount;
            depot.stock += order.amount;
            committed_ships.erase(ship);
            order.status = DeliveryStatus::Delivered;
            order.reason.clear();
            return true;
        }

        bool abort(std::uint64_t id, bool destroyed = false) {
            auto& order = orders.at(id);
            if (order.status == DeliveryStatus::Reserved) {
                inventory.at(order.source).reserved_out -= order.amount;
                order.status = DeliveryStatus::Cancelled;
            } else if (order.status == DeliveryStatus::InCargo && destroyed) {
                if (order.amount > std::numeric_limits<std::uint64_t>::max() - lost_lots)
                    throw std::overflow_error("logistics loss counters exhausted");
                lost_lots += order.amount;
                order.status = DeliveryStatus::Lost;
            } else return false;
            inventory.at(order.destination).reserved_in -= order.amount;
            committed_ships.erase(order.ship);
            return true;
        }
};

}
