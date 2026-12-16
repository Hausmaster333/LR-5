#pragma once

#include <cstddef>
#include <numeric>
#include <vector>
#include <utility>

namespace containers {

class DisjointSet {
    private:
        std::vector<std::size_t> parent;
        std::vector<std::size_t> sizes;
        std::size_t remaining;

    public:
        explicit DisjointSet(std::size_t count) : parent(count), sizes(count, 1), remaining(count) {
            std::iota(parent.begin(), parent.end(), std::size_t{});
        }

        std::size_t find(std::size_t index) {
            static_cast<void>(parent.at(index));
            while (index != parent[index]) {
                parent[index] = parent[parent[index]];
                index = parent[index];
            }
            return index;
        }

        bool unite(std::size_t a, std::size_t b) {
            a = find(a);
            b = find(b);
            if (a == b) return false;
            if (sizes[a] < sizes[b] || (sizes[a] == sizes[b] && b < a)) std::swap(a, b);
            parent[b] = a;
            sizes[a] += sizes[b];
            --remaining;
            return true;
        }

        std::size_t components() const noexcept { return remaining; }
};

} // namespace containers
