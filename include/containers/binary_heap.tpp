#pragma once

#include <stdexcept>
#include <utility>

namespace containers {

template <class T, class Compare>
BinaryMinHeap<T, Compare>::BinaryMinHeap(Compare order) : compare(std::move(order)) {}

template <class T, class Compare>
void BinaryMinHeap<T, Compare>::push(T value) {
    const auto tail = items.size();
    auto index = tail;
    // Сравниваем до вставки: исключение компаратора не меняет очередь.
    while (index != 0) {
        const auto parent = (index - 1) / 2;
        if (!compare(value, items[parent].value)) break;
        index = parent;
    }
    items.push_back({std::move(value)});
    if (index == tail) return;

    auto item = std::move(items.back());
    for (auto hole = tail; hole != index; hole = (hole - 1) / 2) {
        items[hole] = std::move(items[(hole - 1) / 2]);
    }
    items[index] = std::move(item);
}

template <class T, class Compare>
const T& BinaryMinHeap<T, Compare>::peek() const {
    if (empty()) throw std::out_of_range("peek on empty heap");
    return items.front().value;
}

template <class T, class Compare>
T BinaryMinHeap<T, Compare>::pop() {
    if (empty()) throw std::out_of_range("pop on empty heap");
    auto result = std::move(items.front().value);
    const auto count = items.size() - 1;
    if (count != 0) {
        std::size_t index = 0;
        // Проверяем наличие потомка до умножения индекса.
        while (index < count / 2) {
            auto child = index * 2 + 1;
            if (child + 1 < count && compare(items[child + 1].value, items[child].value)) ++child;
            if (!compare(items[child].value, items.back().value)) break;
            items[index] = std::move(items[child]);
            index = child;
        }
        items[index] = std::move(items.back());
    }
    items.pop_back();
    return result;
}

template <class T, class Compare>
bool BinaryMinHeap<T, Compare>::empty() const noexcept {
    return items.empty();
}

template <class T, class Compare>
std::size_t BinaryMinHeap<T, Compare>::size() const noexcept {
    return items.size();
}

template <class T, class Compare>
void BinaryMinHeap<T, Compare>::clear() noexcept {
    items.clear();
}

} // namespace containers
