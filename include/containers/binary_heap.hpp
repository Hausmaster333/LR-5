#pragma once

#include <cstddef>
#include <functional>
#include <vector>

namespace containers {

template <class T, class Compare = std::less<T>>
class BinaryMinHeap {
    private:
        // Обёртка даёт настоящую ссылку в peek() даже для bool.
        struct Item {
            T value;
        };

        std::vector<Item> items;
        [[no_unique_address]] Compare compare;

    public:
        BinaryMinHeap() = default;
        explicit BinaryMinHeap(Compare order);

        void push(T value);
        const T& peek() const;
        T pop();
        bool empty() const noexcept;
        std::size_t size() const noexcept;
        void clear() noexcept;
};

} // namespace containers

#include "containers/binary_heap.tpp"
