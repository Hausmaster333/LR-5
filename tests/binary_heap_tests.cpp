#include "graph_test_support.hpp"

#include <containers/binary_heap.hpp>

#include <concepts>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <queue>
#include <random>
#include <stdexcept>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace {

using containers::BinaryMinHeap;
using graph_tests::expect;
using graph_tests::expect_throws;

static_assert(std::same_as<decltype(std::declval<const BinaryMinHeap<int>&>().peek()), const int&>);
static_assert(std::same_as<decltype(std::declval<const BinaryMinHeap<bool>&>().peek()), const bool&>);

void test_boundaries() {
    BinaryMinHeap<int> heap;
    expect(heap.empty() && heap.size() == 0, "new heap");
    expect_throws<std::out_of_range>([&] { heap.peek(); }, "peek on empty heap");
    expect_throws<std::out_of_range>([&] { heap.pop(); }, "pop on empty heap");
    heap.push(7);
    expect(heap.size() == 1 && heap.peek() == 7 && heap.pop() == 7 && heap.empty(), "single element");
    for (int i = 4095; i >= 0; --i) heap.push(i);
    heap.push(heap.peek());
    expect(heap.pop() == 0, "push an aliased value");
    for (int i = 0; i < 4096; ++i) expect(heap.pop() == i, "descending inserts");
    heap.push(2);
    heap.clear();
    heap.clear();
    heap.push(4);
    expect(heap.pop() == 4 && heap.empty(), "reuse after clear");

    const auto checked = [](int a, int b) {
        if (a < 0) throw std::invalid_argument("negative key");
        return a < b;
    };
    BinaryMinHeap<int, decltype(checked)> positive(checked);
    positive.push(3);
    expect_throws<std::invalid_argument>([&] { positive.push(-1); }, "throwing comparison");
    expect(positive.size() == 1 && positive.peek() == 3, "rejected insert leaves the heap intact");

    BinaryMinHeap<bool> flags;
    flags.push(true);
    flags.push(false);
    expect(!flags.peek() && !flags.pop() && flags.pop(), "bool values");

    auto compare = [sign = -1](const auto& a, const auto& b) { return sign * *a < sign * *b; };
    BinaryMinHeap<std::unique_ptr<int>, decltype(compare)> owned(compare);
    for (const int value : {1, 4, 2}) owned.push(std::make_unique<int>(value));
    expect(*owned.pop() == 4 && *owned.pop() == 2 && *owned.pop() == 1, "stateful order and move-only values");
}

template <class Make, class KeyOf>
void check_comparison_exceptions(Make make, KeyOf key_of) {
    using Key = std::invoke_result_t<Make&, int>;
    constexpr int count = 63;
    std::size_t comparisons = 0;
    std::optional<std::size_t> fail_at;
    const auto compare = [&](const Key& left, const Key& right) {
        const auto step = comparisons++;
        if (fail_at && step == *fail_at) throw std::runtime_error("heap comparison failed");
        return key_of(left) < key_of(right);
    };
    const auto make_heap = [&] {
        BinaryMinHeap<Key, decltype(compare)> heap(compare);
        for (int i = 1; i <= count; ++i) heap.push(make(i));
        return heap;
    };
    const auto verify = [&](auto operation) {
        auto baseline = make_heap();
        comparisons = 0;
        operation(baseline);
        const auto steps = comparisons;
        expect(steps > 2, "exercise more than one level of the heap");
        for (std::size_t step = 0; step < steps; ++step) {
            auto heap = make_heap();
            comparisons = 0;
            fail_at = step;
            expect_throws<std::runtime_error>([&] { operation(heap); }, "throw at each comparison");
            fail_at.reset();

            expect(heap.size() == count && key_of(heap.peek()) == 1, "same size and root after exception");
            for (int expected = 1; expected <= count; ++expected) {
                expect(key_of(heap.pop()) == expected, "all keys survive in the same order");
            }
            expect(heap.empty(), "fully drained after exception");
        }
    };
    verify([](auto& heap) { (void)heap.pop(); });
    verify([&](auto& heap) { heap.push(make(0)); });
}

void test_comparison_exceptions() {
    check_comparison_exceptions([](int value) { return value; }, std::identity{});
    check_comparison_exceptions(
        [](int value) { return std::make_unique<int>(value); },
        [](const std::unique_ptr<int>& value) {
            expect(value != nullptr, "heap still owns the original value");
            return *value;
        });
}

void test_against_reference() {
    using Key = std::tuple<int, int, int>;
    BinaryMinHeap<Key> heap;
    std::priority_queue<Key, std::vector<Key>, std::greater<Key>> reference;
    std::mt19937 random(43123);
    for (int i = 0; i < 50000; ++i) {
        const auto action = random() % 100;
        if (reference.empty() || action < 60) {
            const Key key{random() % 5, random() % 7, random() % 3};
            heap.push(key);
            reference.push(key);
        } else if (action < 92) {
            expect(heap.pop() == reference.top(), "same minimum removed");
            reference.pop();
        } else if (action == 99) {
            heap.clear();
            reference = {};
        }
        expect(heap.empty() == reference.empty() && heap.size() == reference.size(), "same heap size");
        if (!heap.empty()) expect(heap.peek() == reference.top(), "same minimum after each operation");
    }
    while (!reference.empty()) {
        expect(heap.pop() == reference.top(), "same remaining keys");
        reference.pop();
    }
    expect(heap.empty(), "fully drained");
}

} // namespace

int main() {
    return graph_tests::run([] {
        test_boundaries();
        test_comparison_exceptions();
        test_against_reference();
    });
}
