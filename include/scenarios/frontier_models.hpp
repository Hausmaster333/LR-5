#pragma once

#include "sim/models/frontier_models.hpp"

namespace scenarios {

// Наличие оформления задаёт автор модели. Неизвестные модели рисуются по габаритам.
struct HullArtwork {};

sim::FrontierModels frontier_models(std::uint32_t capacity, bool pilot);

} // namespace scenarios
