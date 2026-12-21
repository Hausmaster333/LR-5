#pragma once

#include <cstdint>
#include <string>

namespace sim {

struct CircularPairDefinition {
    std::uint32_t system{};
    std::uint32_t primary{};
    std::uint32_t secondary{};
    double separation{};
    double phase{};
    std::string primary_label;
    std::string secondary_label;
    double epoch{};
    bool clockwise{};
};

} // namespace sim
