#pragma once

#include <cstdint>

namespace spatial {

using Id = std::uint32_t;
struct Point { double x{}; double y{}; };
struct Item { Id id{}; Point point; };
struct Box { Point lo; Point hi; };

} // namespace spatial
