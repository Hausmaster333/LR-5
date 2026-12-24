#include "sim/flight/flight_objects.hpp"
#include "sim/physics/constants.hpp"

namespace sim {

// Возвращает расход топлива двигателя
double Engine::mass_flow_at_full_thrust() const {
    if (specific_impulse <= 0.0) {
        return 0.0;
    }

    return maximum_thrust / (specific_impulse * constants::standard_gravity);
}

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

} // namespace sim
