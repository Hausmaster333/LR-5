#pragma once

#include "sim/models/prototype_catalog.hpp"

namespace sim {

struct FrontierModels {
    std::shared_ptr<const PrototypeCatalog> catalog;
    PrototypeId depot;
    PrototypeId carrier;
    std::optional<PrototypeId> courier;
};

FrontierModels frontier_models(std::uint32_t capacity, bool pilot);

} // namespace sim
