#pragma once


namespace sim {

struct OrbitalElements {
    double semi_major_axis{0.0}; // Большая полуось, м
    double eccentricity{0.0}; // Эксцентриситет орбиты
    double periapsis{0.0}; // Радиус перицентра, м
    double apoapsis{0.0}; // Радиус апоцентра, м
    double specific_energy{0.0}; // Удельная орбитальная энергия, Дж/кг
    double phase_error_distance{0.0}; // Ошибка stationkeeping, м
};

} // namespace sim
