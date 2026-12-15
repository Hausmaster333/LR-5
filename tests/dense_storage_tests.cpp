#include "graph_test_support.hpp"

#include <containers/dense_storage.hpp>

#include <concepts>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

using graph_tests::expect;
using graph_tests::expect_throws;

struct Id {
    std::uint32_t value;

    bool operator==(const Id&) const = default;
};

struct SmallId {
    std::uint8_t value;
};

using Storage = containers::DenseStorage<std::string, Id>;

static_assert(std::same_as<Storage::Index, std::uint32_t>);
static_assert(std::same_as<decltype(std::declval<Storage&>().get(Id{})), std::string&>);
static_assert(std::same_as<decltype(std::declval<const Storage&>().get(Id{})), const std::string&>);
static_assert(std::same_as<decltype(std::declval<Storage&>().at(0)), std::string&>);
static_assert(std::same_as<decltype(std::declval<const Storage&>().at(0)), const std::string&>);

struct Owned {
    static inline int alive = 0;
    std::unique_ptr<int> value;

    explicit Owned(int initial) : value(std::make_unique<int>(initial)) { ++alive; }
    Owned(Owned&& other) noexcept : value(std::move(other.value)) { ++alive; }
    Owned& operator=(Owned&&) noexcept = default;
    ~Owned() { --alive; }
};

struct CopyFallback {
    static inline bool reject_copy = false;
    static inline int alive = 0;
    int value;

    explicit CopyFallback(int initial) : value(initial) {
        if (initial < 0) {
            throw std::runtime_error("construction failed");
        }
        ++alive;
    }

    CopyFallback(const CopyFallback& other) : value(other.value) {
        if (reject_copy) {
            throw std::runtime_error("copy failed");
        }
        ++alive;
    }

    CopyFallback(CopyFallback&&) {
        throw std::runtime_error("move used for growth");
    }

    CopyFallback& operator=(CopyFallback&& other) noexcept {
        value = other.value;
        return *this;
    }

    ~CopyFallback() { --alive; }
};

void test_ids_and_relocation() {
    Storage storage;
    expect(storage.empty() && storage.size() == 0, "new storage is empty");
    const std::string equal = "equal";
    const auto a = storage.add(equal);
    const auto b = storage.add(storage.get(a));
    const auto c = storage.add(std::string("third"));
    expect(a == Id{0} && b == Id{1} && c == Id{2}, "equal values get distinct IDs");
    expect(storage.get(a) == storage.get(b), "self-aliasing insertion copies the existing value");

    const auto moved = storage.remove(b);
    expect(moved && moved->from == 2 && moved->to == 1, "deleting from the middle reports relocation");
    expect(!storage.contains(b) && storage.contains(c), "only the removed ID is invalid");
    expect(storage.index_of(c) == 1 && storage.id_at(1) == c, "moved value has matching ID and index");
    expect(storage.at(1) == "third", "moved value is preserved");
    for (Storage::Index index = 0; index < storage.size(); ++index) {
        expect(storage.index_of(storage.id_at(index)) == index, "both lookup directions agree");
    }

    expect(!storage.remove(c), "removing the tail succeeds without relocation");
    expect_throws<std::out_of_range>([&] { storage.remove(c); }, "repeated removal is rejected");
    expect_throws<std::out_of_range>([&] { storage.get(b); }, "stale ID is rejected");
    expect_throws<std::out_of_range>([&] { storage.index_of(Id{99}); }, "unknown ID is rejected");
    expect_throws<std::out_of_range>([&] { storage.at(1); }, "upper position bound is rejected");
    expect_throws<std::out_of_range>([&] { storage.id_at(1); }, "upper ID lookup bound is rejected");

    storage.clear();
    storage.clear();
    storage.reserve(64);
    const auto d = storage.emplace(3, 'd');
    expect(d == Id{3} && !storage.contains(a), "clear and reserve preserve ID history");
    expect(storage.at(0) == "ddd", "clear permits fresh insertion at index zero");
}

void test_move_only_lifetime() {
    {
        containers::DenseStorage<Owned, Id> storage;
        storage.reserve(2);
        expect(Owned::alive == 0, "reserve does not construct values");
        const auto first = storage.emplace(100);
        Id last = first;
        for (int value = 101; value < 170; ++value) {
            last = storage.emplace(value);
        }
        expect(Owned::alive == 70 && *storage.get(first).value == 100, "growth preserves owned resources");
        storage.remove(first);
        expect(Owned::alive == 69 && storage.index_of(last) == 0 && *storage.get(last).value == 169,
            "removal moves the tail resource and destroys one value");
        storage.clear();
        expect(Owned::alive == 0, "clear destroys all live values");
        storage.emplace(75);
    }
    expect(Owned::alive == 0, "destruction releases the remaining value");
}

void test_constructor_failure_and_copy_fallback() {
    {
        containers::DenseStorage<CopyFallback, Id> storage;
        const auto first = storage.emplace(25);
        expect_throws<std::runtime_error>([&] { storage.emplace(-1); }, "constructor failure is reported");
        expect(storage.size() == 1 && storage.get(first).value == 25 && CopyFallback::alive == 1,
            "failed construction preserves the live value");

        CopyFallback::reject_copy = true;
        expect_throws<std::runtime_error>([&] { storage.reserve(100); }, "copy during growth can fail");
        CopyFallback::reject_copy = false;
        expect(storage.size() == 1 && storage.get(first).value == 25 && CopyFallback::alive == 1,
            "failed growth preserves the live value");

        storage.reserve(100);
        const auto second = storage.emplace(27);
        expect(second == Id{1} && storage.get(second).value == 27, "failed insertion consumes no ID");
        storage.remove(first);
        expect(storage.get(second).value == 27 && CopyFallback::alive == 1, "copy fallback permits relocation");
    }
    expect(CopyFallback::alive == 0, "fallback values are destroyed");
}

void test_id_limit() {
    containers::DenseStorage<int, SmallId> storage;
    constexpr auto count = static_cast<unsigned>(std::numeric_limits<std::uint8_t>::max()) + 1;
    storage.reserve(count);
    for (unsigned index = 0; index < count; ++index) {
        const auto id = storage.emplace(static_cast<int>(index));
        expect(id.value == index, "all representable IDs are issued once");
    }
    storage.remove(SmallId{2});
    expect_throws<std::length_error>([&] { storage.reserve(count); }, "reserve checks remaining IDs");
    expect_throws<std::length_error>([&] { storage.emplace(1000); }, "ID exhaustion throws without wrap");
    expect(storage.size() == count - 1 && !storage.contains(SmallId{2})
        && storage.get(SmallId{255}) == 255 && storage.index_of(SmallId{255}) == 2,
        "exhaustion preserves live data and lookup");
    storage.clear();
    expect_throws<std::length_error>([&] { storage.emplace(0); }, "clear cannot reset exhausted IDs");
}

} // namespace

int main() {
    return graph_tests::run([] {
        test_ids_and_relocation();
        test_move_only_lifetime();
        test_constructor_failure_and_copy_fallback();
        test_id_limit();
    });
}
