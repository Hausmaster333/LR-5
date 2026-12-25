namespace sim {

template <class Assign>
bool LogisticsLedger::reserve_and_assign(std::uint64_t id, Assign&& assign) {
    auto& order = orders.at(id);
    const auto source = inventory.find(order.source);
    const auto target = inventory.find(order.destination);
    const bool mining = order.purpose == DeliveryPurpose::Extraction;
    if (order.status != DeliveryStatus::Queued || source == inventory.end() ||
        target == inventory.end() || source == target || !order.amount ||
        source->second.kind != target->second.kind ||
        (mining ? !source->second.field || order.amount > deposits.at(*source->second.field).available()
                : order.amount > source->second.stock - source->second.reserved_out) ||
        order.amount > target->second.capacity - target->second.stock - target->second.reserved_in ||
        busy(order.ship)) return false;
    // Явная перевозка может превышать целевой запас. Снабжение закрывает только текущий дефицит.
    if (order.purpose == DeliveryPurpose::Supply &&
        (order.amount > source->second.surplus() || order.amount > target->second.shortage())) return false;
    const auto [commitment, inserted] = committed_ships.emplace(order.ship, id);
    if (!inserted) return false;
    try {
        std::forward<Assign>(assign)();
    } catch (...) {
        committed_ships.erase(commitment);
        throw;
    }
    if (mining) deposits.at(*source->second.field).reserved += order.amount;
    else source->second.reserved_out += order.amount;
    target->second.reserved_in += order.amount;
    order.status = DeliveryStatus::Reserved;
    return true;
}

}
