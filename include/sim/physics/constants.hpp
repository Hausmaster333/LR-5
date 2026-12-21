#pragma once

#include "travel/tick.hpp"
#include <cstddef>

namespace sim {

namespace constants {

constexpr double pi = 3.14159265358979323846;
constexpr double gravitational_constant = 6.67430e-11; // м^3/(кг*с^2)
constexpr double standard_gravity = 9.80665; // м/с^2
constexpr double fixed_time_step = 1.0 / static_cast<double>(travel::ticks_per_second); // с
constexpr double astronomical_unit = 149'597'870'700.0; // м
constexpr double light_year = 9.4607304725808e15; // м
constexpr double solar_mass = 1.9885e30; // кг
constexpr double solar_radius = 695.7e6; // м
constexpr double earth_mass = 5.97237e24; // кг
constexpr double earth_radius = 6.371e6; // м

constexpr double saturn_mass = 5.6834e26; // кг
constexpr double saturn_mean_radius = 58.232e6; // м
constexpr double pan_mass = 4.95e15; // кг
constexpr double pan_mean_radius = 14.1e3; // м
constexpr double pan_orbital_radius = 133.584e6; // м
constexpr double a_ring_inner_radius = 122.170e6; // м
constexpr double a_ring_outer_radius = 136.775e6; // м

constexpr double station_dry_mass = 12.0e9; // кг
constexpr double stationkeeping_fuel = 1.0e9; // кг
constexpr double station_width = 1400.0; // м
constexpr double station_height = 800.0; // м
constexpr double station_shield_radius = 1800.0; // м
constexpr double station_attitude_specific_impulse = 3000.0; // с
constexpr double station_max_angular_acceleration = 5.0e-6;  // рад/с^2

constexpr std::size_t target_asteroid_population = 60;
constexpr std::size_t maximum_asteroid_population = 80;

} // namespace constants

} // namespace sim
