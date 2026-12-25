#pragma once

#include "sim/world/deposit.hpp"

#include <algorithm>
#include <vector>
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

struct DepotAddress {
    std::uint32_t id{};
    std::uint32_t beacon{};
    std::uint32_t station{};
};

// Партия может содержать сырьё и прочие материалы. Общий объём учитывается в лотах.
struct Minerals {
    std::uint64_t ore{};
    std::uint64_t ice{};

    void add(Mineral kind, std::uint64_t amount) noexcept {
        (kind == Mineral::Ore ? ore : ice) += amount;
    }

    Minerals take(std::uint64_t amount) noexcept {
        const auto rock = std::min(amount, ore);
        const auto water = std::min(amount - rock, ice);
        ore -= rock;
        ice -= water;
        return {rock, water};
    }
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
    std::uint32_t beacon{};
    std::uint32_t station{};

    Minerals minerals{};
    std::optional<std::size_t> field{};

    std::uint64_t surplus() const noexcept {
        const auto available = stock - reserved_out;
        return available > desired ? available - desired : 0;
    }

    std::uint64_t shortage() const noexcept {
        const auto assigned = stock + reserved_in;
        return assigned < desired ? desired - assigned : 0;
    }
};

enum class DeliveryPurpose {
    Transfer,
    Supply,
    Extraction
};

struct DeliveryOrder {
    std::uint64_t id;
    std::uint32_t ship;
    std::uint32_t source;
    std::uint32_t destination;
    std::uint64_t amount;
    std::optional<factions::FactionId> authority;
    DeliveryStatus status{DeliveryStatus::Queued};
    DeliveryPurpose purpose{DeliveryPurpose::Transfer};
    std::string reason;
    std::uint64_t completion{};
    bool loaded_at_dock{};
    bool delivered_at_dock{};
    Minerals minerals{};
};

class LogisticsLedger {
    private:
        friend class Frontier;
        std::vector<Deposit> deposits;
        std::uint64_t mobile_mined{};
        std::map<std::uint32_t, Depot> inventory;
        std::map<std::uint64_t, DeliveryOrder> orders;
        std::map<std::uint32_t, std::uint64_t> committed_ships;
        std::uint64_t sequence{};
        std::uint64_t completed{};
        std::uint64_t pruned{};

        void finish(DeliveryOrder& order, DeliveryStatus status) noexcept {
            order.status = status;
            order.completion = ++completed;
        }

        std::uint64_t lost_lots{};

    public:
        // Очищаем пакетами между тиками, когда статистика уже учла все итоги.
        // Старый заказ, завершённый сегодня, живёт столько же, сколько новый.
        static constexpr std::size_t history_limit = 2048;

        void trim_history() {
            if (completed - pruned < history_limit + 256) return;
            const auto cutoff = completed - history_limit;
            std::erase_if(orders, [cutoff](const auto& pair) {
                const auto stamp = pair.second.completion;
                return stamp && stamp <= cutoff;
            });
            pruned = cutoff;
        }

        bool add(std::uint32_t id, std::uint64_t stock, std::uint64_t capacity, std::uint64_t desired,
                 CargoKind kind = CargoKind::Materials, std::uint32_t anchor = 0, std::uint32_t station = 0) {
            return id && capacity && stock <= capacity && desired <= capacity &&
                inventory.emplace(id, Depot{stock, capacity, 0, 0, desired, kind, 0, 0, anchor, station}).second;
        }

        const Deposit* field(const Depot& depot) const noexcept {
            return depot.field && *depot.field < deposits.size() ? &deposits[*depot.field] : nullptr;
        }

        bool supply(std::uint32_t id, std::uint64_t amount, std::optional<Mineral> mineral = {}) {
            const auto found = inventory.find(id);
            if (found == inventory.end() || !amount) return false;
            auto& d = found->second;
            if (amount > d.capacity - d.stock - d.reserved_in ||
                amount > std::numeric_limits<std::uint64_t>::max() - d.supplied) return false;
            d.stock += amount;
            d.supplied += amount;
            if (mineral) d.minerals.add(*mineral, amount);
            return true;
        }

        bool consume(std::uint32_t id, std::uint64_t amount) {
            const auto found = inventory.find(id);
            if (found == inventory.end() || !amount) return false;
            auto& d = found->second;
            if (amount > d.stock - d.reserved_out ||
                amount > std::numeric_limits<std::uint64_t>::max() - d.consumed) return false;
            d.stock -= amount;
            d.consumed += amount;
            d.minerals.take(amount);
            return true;
        }

        const std::map<std::uint32_t, Depot>& depots() const noexcept { return inventory; }
        std::uint64_t lost() const noexcept { return lost_lots; }
        bool busy(std::uint32_t ship) const noexcept { return committed_ships.contains(ship); }
        const std::map<std::uint32_t, std::uint64_t>& commitments() const noexcept {
            return committed_ships;
        }

        const DeliveryOrder* get(std::uint64_t id) const noexcept {
            const auto found = orders.find(id);
            return found == orders.end() ? nullptr : &found->second;
        }

        std::uint64_t submit(std::uint32_t ship, std::uint32_t source, std::uint32_t destination,
                             std::uint64_t amount, std::optional<factions::FactionId> authority,
                             DeliveryPurpose purpose = DeliveryPurpose::Transfer) {
            if (sequence >= std::numeric_limits<std::uint32_t>::max() - 0x80000000ULL) {
                throw std::overflow_error("strategy order identity exhausted");
            }
            const auto id = sequence + 1;
            orders.emplace(id, DeliveryOrder{id, ship, source, destination, amount, authority,
                                             DeliveryStatus::Queued, purpose, {}});
            sequence = id;
            return id;
        }

        void deny(std::uint64_t id, std::string reason) {
            auto& order = orders.at(id);
            if (order.status != DeliveryStatus::Queued) return;
            order.reason = std::move(reason);
            finish(order, DeliveryStatus::Denied);
        }

        void wait_reason(std::uint64_t id, std::string reason) {
            auto& order = orders.at(id);
            if (order.status == DeliveryStatus::Reserved || order.status == DeliveryStatus::InCargo)
                order.reason = std::move(reason);
        }

        template <class Assign>
        bool reserve_and_assign(std::uint64_t id, Assign&& assign);

        bool reserve(std::uint64_t id) {
            return reserve_and_assign(id, [] {});
        }

        bool load(std::uint64_t id, std::uint32_t ship, std::uint32_t at, bool docked = false) {
            auto& order = orders.at(id);
            if (order.status != DeliveryStatus::Reserved || order.ship != ship || order.source != at) return false;
            auto& depot = inventory.at(order.source);
            if (order.purpose == DeliveryPurpose::Extraction) {
                auto& site = deposits.at(*depot.field);
                site.reserved -= order.amount;
                site.remaining -= order.amount;
                mobile_mined += order.amount;
                order.minerals.add(site.mineral, order.amount);
            } else {
                depot.reserved_out -= order.amount;
                depot.stock -= order.amount;
                order.minerals = depot.minerals.take(order.amount);
            }
            order.status = DeliveryStatus::InCargo;
            order.loaded_at_dock = docked;
            order.reason.clear();
            return true;
        }

        bool deliver(std::uint64_t id, std::uint32_t ship, std::uint32_t at, bool docked = false) {
            auto& order = orders.at(id);
            if (order.status != DeliveryStatus::InCargo || order.ship != ship || order.destination != at) return false;
            auto& depot = inventory.at(order.destination);
            depot.reserved_in -= order.amount;
            depot.stock += order.amount;
            depot.minerals.ore += order.minerals.ore;
            depot.minerals.ice += order.minerals.ice;
            committed_ships.erase(ship);
            order.delivered_at_dock = docked;
            finish(order, DeliveryStatus::Delivered);
            order.reason.clear();
            return true;
        }

        bool abort(std::uint64_t id, bool destroyed = false) {
            auto& order = orders.at(id);
            if (order.status == DeliveryStatus::Queued) {
                finish(order, DeliveryStatus::Cancelled);
                return true;
            }
            if (order.status == DeliveryStatus::Reserved) {
                auto& source = inventory.at(order.source);
                if (order.purpose == DeliveryPurpose::Extraction) deposits.at(*source.field).reserved -= order.amount;
                else source.reserved_out -= order.amount;
                finish(order, DeliveryStatus::Cancelled);
            } else if (order.status == DeliveryStatus::InCargo && destroyed) {
                if (order.amount > std::numeric_limits<std::uint64_t>::max() - lost_lots)
                    throw std::overflow_error("logistics loss counters exhausted");
                lost_lots += order.amount;
                finish(order, DeliveryStatus::Lost);
            } else return false;
            inventory.at(order.destination).reserved_in -= order.amount;
            committed_ships.erase(order.ship);
            return true;
        }
};

}

#include "logistics.tpp"
