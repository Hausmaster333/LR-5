#include "sim/flight/spacecraft.hpp"
#include "sim/physics/constants.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

namespace sim {

namespace {
std::array<double, 3> carried_mass_parts(const Spacecraft& ship) {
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
double Spacecraft::total_mass() const {
    const auto parts = carried_mass_parts(*this);
    return std::accumulate(parts.begin(), parts.end(), dry_mass + fuel_mass);
}

// Возвращает момент инерции корабля
double Spacecraft::moment_of_inertia() const {
    // Считаем массу оставшегося боезапаса
    const auto parts = carried_mass_parts(*this);
    const double ammunition_mass = (parts[0] + parts[1]) + parts[2];

    // Складываем инерцию корпуса, топлива и боезапаса
    const double hull = dry_mass * (length * length + width * width) / 12.0;
    const double fuel = fuel_mass * (
        0.45 * length * 0.45 * length
        + 0.35 * width * 0.35 * width
    ) / 12.0;
    const double ammunition = ammunition_mass * (
        0.30 * length * 0.30 * length
        + 0.25 * width * 0.25 * width
    ) / 12.0;

    const double inertia = hull + fuel + ammunition;
    return std::isfinite(inertia) ? std::max(1.0, inertia) : inertia;
}

void Spacecraft::update_mass_properties() {
    body.mass = total_mass();
    body.inertia = moment_of_inertia();
}

} // namespace sim
