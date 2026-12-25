#pragma once

#include "sim/models/prototype_catalog.hpp"

namespace sim {

struct FrontierModels {
    std::shared_ptr<const PrototypeCatalog> catalog;
    PrototypeId depot;
    PrototypeId carrier;
    std::optional<PrototypeId> courier;
    std::optional<PrototypeId> dock_only{};
    std::optional<PrototypeId> mine{};
    std::optional<PrototypeId> miner{};
};

} // namespace sim
