#include "sim/flight/flight_objects.hpp"
#include "sim/physics/constants.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

namespace sim {

namespace {
std::array<double, 3> carried_mass_parts(const auto& ship) {
    return {ship.standard_ammo * ship.standard_missile.wet_mass,
            ship.homing_ammo * ship.homing_missile.wet_mass,
            ship.railgun_ammo * ship.railgun.projectile_mass};
}
}

// Возвращает расход топлива двигателя
double Engine::mass_flow_at_full_thrust() const {
    if (specific_impulse <= 0.0) {
        return 0.0;
    }

    return maximum_thrust / (specific_impulse * constants::standard_gravity);
}

// Возвращает полную массу корабля
static double total_mass_of(const auto& ship) {
    const auto parts = carried_mass_parts(ship);
    return std::accumulate(parts.begin(), parts.end(), ship.dry_mass + ship.fuel_mass);
}

// Возвращает момент инерции корабля
static double inertia_of(const auto& ship) {
    // Считаем массу оставшегося боезапаса
    const auto parts = carried_mass_parts(ship);
    const double ammunition_mass = (parts[0] + parts[1]) + parts[2];

    // Складываем инерцию корпуса, топлива и боезапаса
    const double hull = ship.dry_mass * (ship.length * ship.length + ship.width * ship.width) / 12.0;
    const double fuel = ship.fuel_mass * (
        0.45 * ship.length * 0.45 * ship.length
        + 0.35 * ship.width * 0.35 * ship.width
    ) / 12.0;
    const double ammunition = ammunition_mass * (
        0.30 * ship.length * 0.30 * ship.length
        + 0.25 * ship.width * 0.25 * ship.width
    ) / 12.0;

    const double inertia = hull + fuel + ammunition;
    return std::isfinite(inertia) ? std::max(1.0, inertia) : inertia;
}


double Spacecraft::total_mass() const { return total_mass_of(*this); }
double Spacecraft::moment_of_inertia() const { return inertia_of(*this); }

template <bool ReadOnly>
double FlightState<ReadOnly>::total_mass() const { return assembly_mass.unloaded.mass; }

template <bool ReadOnly>
double FlightState<ReadOnly>::moment_of_inertia() const { return assembly_mass.unloaded.inertia; }

template <bool ReadOnly>
void FlightState<ReadOnly>::update_mass_properties() requires (!ReadOnly) {
    assembly.refresh();
}

template <bool ReadOnly>
void FlightState<ReadOnly>::set_fuel(double quantity) requires (!ReadOnly) {
    assembly.set_fuel(quantity);
}

template struct FlightState<true>;
template struct FlightState<false>;

void Spacecraft::update_mass_properties() {
    body.mass = total_mass();
    body.inertia = moment_of_inertia();
}

} // namespace sim
