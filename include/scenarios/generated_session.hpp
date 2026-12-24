#pragma once

#include <sim/world/frontier.hpp>

#include <cstdint>
#include <memory>

namespace scenarios {

std::unique_ptr<sim::Frontier> generated_session(std::uint64_t seed);

} // namespace scenarios
