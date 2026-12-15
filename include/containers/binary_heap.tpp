#pragma once

#include <array>
#include <limits>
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
        if (!compare(std::as_const(value), std::as_const(items[parent].value))) break;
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
    const auto count = items.size() - 1;
    std::array<std::size_t, std::numeric_limits<std::size_t>::digits> path;
    std::size_t depth = 0;
    std::size_t hole = 0;
    const auto less_at = [&](std::size_t left, std::size_t right) {
        return static_cast<bool>(compare(std::as_const(items[left].value), std::as_const(items[right].value)));
    };

    // Сначала ищем место хвоста, не изменяя элементы до конца сравнений.
    while (hole < count / 2) {
        auto child = hole * 2 + 1;
        if (child + 1 < count && less_at(child + 1, child)) ++child;
        if (!less_at(child, count)) break;
        path[depth++] = child;
        hole = child;
    }

    // После сравнений переносим элементы без исключений и без выделения памяти.
    auto result = std::move(items.front().value);
    if (count != 0) {
        std::size_t parent = 0;
        for (std::size_t i = 0; i < depth; ++i) {
            const auto child = path[i];
            items[parent] = std::move(items[child]);
            parent = child;
        }
        items[parent] = std::move(items.back());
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
