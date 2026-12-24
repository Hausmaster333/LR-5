#include <ecs/ecs.hpp>

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <memory>
#include <source_location>
#include <stdexcept>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace {

struct Position { int value; };
struct Velocity { int value; };
struct Label { std::unique_ptr<int> value; };

struct ThrowingComponent {
    explicit ThrowingComponent(int initial) : value(initial) {
        if (value < 0) {
            throw std::runtime_error("component construction failed");
        }
    }

    int value;
};

struct ReentrantComponent {
    explicit ReentrantComponent(ecs::Registry& registry) {
        registry.create();
    }
};

struct TestFailure {
    const char* message;
    std::source_location location;
};

void expect(bool condition, const char* message,
    std::source_location location = std::source_location::current()) {
    if (!condition) {
        throw TestFailure{message, location};
    }
}

template <class Error, class Action>
void expect_throws(Action&& action, const char* message,
    std::source_location location = std::source_location::current()) {
    try {
        std::forward<Action>(action)();
    } catch (const Error&) {
        return;
    }
    throw TestFailure{message, location};
}

static_assert(sizeof(ecs::Entity) == 2 * sizeof(std::uint32_t));
static_assert(!std::is_default_constructible_v<ecs::CommandResult>);
static_assert(!std::is_copy_constructible_v<ecs::Registry>);
static_assert(!std::is_move_constructible_v<ecs::Registry>);
static_assert(ecs::Component<Label>);
static_assert(!ecs::Component<const Position>);
static_assert(std::same_as<decltype(std::declval<const ecs::Registry&>().try_get<Position>({})),
    const Position*>);

void test_lifecycle() {
    ecs::Registry registry;
    expect(ecs::null_entity == ecs::Entity{0, 0}, "null handle representation");
    expect(!registry.valid(ecs::null_entity), "null handle is invalid");
    expect(!registry.valid({std::numeric_limits<std::uint32_t>::max(), 1}), "out of bounds handle");
    expect(!registry.destroy(ecs::null_entity), "destroying an invalid handle does nothing");

    const auto first = registry.create();
    const auto second = registry.create();
    const auto third = registry.create();
    ecs::Registry other_registry;
    other_registry.create();
    expect(!other_registry.valid(third), "a foreign handle with no matching slot is invalid");

    registry.emplace<Position>(first, 7);
    registry.emplace<Velocity>(first, 8);
    expect(registry.destroy(first) && registry.destroy(second), "live handles can be destroyed");
    expect(!registry.destroy(first), "repeated destruction does nothing");
    expect(!registry.valid(first), "destroyed handle is stale");

    const auto reused_second = registry.create();
    const auto reused_first = registry.create();
    expect(reused_second == ecs::Entity{second.index, second.generation + 1}, "free stack is LIFO");
    expect(reused_first == ecs::Entity{first.index, first.generation + 1}, "generation advances on reuse");
    expect(registry.valid(third) && registry.valid(reused_first), "unrelated and reused entities live");
    expect(!registry.has<Position>(reused_first) && !registry.has<Velocity>(reused_first),
        "destroy removes every component");

    registry.emplace<Position>(reused_first, 19);
    expect(!registry.has<Position>(first) && registry.try_get<Position>(first) == nullptr,
        "a stale handle cannot read a reused slot");
    expect(!registry.remove<Position>(first) && !registry.destroy(first),
        "a stale handle cannot remove a reused slot");
    expect_throws<ecs::InvalidEntity>([&] { registry.get<Position>(first); }, "get rejects stale handles");
    expect_throws<ecs::InvalidEntity>([&] { registry.emplace<Position>(first, 34); },
        "emplace rejects stale handles");
    expect(registry.get<Position>(reused_first).value == 19, "stale operations preserve the live component");
}

void test_generation_retirement() {
    constexpr auto max_generation = std::numeric_limits<std::uint32_t>::max();
    ecs::EntitySlots<max_generation - 1, 2> slots;
    const auto before_max = slots.create();
    expect(before_max.generation == max_generation - 1, "slot starts before the overflow boundary");
    slots.release(before_max);

    const auto at_max = slots.create();
    expect(at_max == ecs::Entity{before_max.index, max_generation}, "last generation remains usable");
    expect(slots.valid(at_max) && !slots.valid(before_max), "only the current generation is live");
    slots.release(at_max);
    expect(!slots.valid(at_max), "retired handle is invalid");

    const auto next = slots.create();
    expect(next.index != at_max.index && slots.valid(next), "the retired slot is never reused");
    expect_throws<std::length_error>([&] { slots.create(); }, "the slot limit is checked before casting");
    expect(!slots.valid(at_max) && slots.valid(next), "exhaustion preserves the existing slot state");
}

void test_sparse_set() {
    ecs::Registry registry;
    const auto first = registry.create();
    const auto middle = registry.create();
    const auto last = registry.create();

    expect(!registry.has<Position>(first) && registry.try_get<Position>(first) == nullptr,
        "reading from an absent pool yields no component");
    expect(!registry.remove<Position>(first), "removing from an absent pool does nothing");
    expect_throws<ecs::MissingComponent>([&] { registry.get<Position>(first); },
        "get reports a missing component on a live entity");

    registry.emplace<Position>(first, 10);
    registry.emplace<Position>(middle, 20);
    registry.emplace<Position>(last, 30);
    expect_throws<ecs::DuplicateComponent>([&] { registry.emplace<Position>(middle, 21); },
        "duplicate emplace is diagnosed");
    expect(registry.get<Position>(middle).value == 20, "duplicate emplace preserves the component");
    expect(registry.remove<Position>(middle), "middle row can be removed");
    expect(!registry.has<Position>(middle), "removed row has no sparse entry");
    expect(registry.get<Position>(last).value == 30, "last row remains accessible after swap-and-pop");
    expect(registry.remove<Position>(last), "moved row can be removed from its new position");
    expect(!registry.remove<Position>(last), "removing the same component twice does nothing");
    expect(registry.get<Position>(first).value == 10, "the first row remains intact");
    expect(registry.emplace<Position>(middle, 42).value == 42, "a removed component can be reinserted");

    registry.emplace<Label>(first, std::make_unique<int>(11));
    registry.emplace<Label>(last, std::make_unique<int>(31));
    registry.remove<Label>(first);
    expect(*registry.get<Label>(last).value == 31, "move-only component survives a swap");
    registry.emplace<bool>(last, true);
    const bool* value = std::as_const(registry).try_get<bool>(last);
    registry.get<bool>(last) = false;
    expect(value && !*value, "bool access returns an addressable component");
}

void test_view() {
    ecs::Registry registry;
    const auto left = registry.create();
    const auto common = registry.create();
    const auto right = registry.create();
    const auto other_left = registry.create();
    registry.emplace<Position>(left, 1);
    registry.emplace<Position>(common, 2);
    registry.emplace<Position>(other_left, 3);

    const auto absent = registry.view<Position, Velocity>();
    expect(absent.size_hint() == 0 && absent.begin() == absent.end(), "missing pool gives an empty range");
    registry.emplace<Velocity>(common, 10);
    registry.emplace<Velocity>(right, 20);

    const auto joined = registry.view<Position, Velocity>();
    static_assert(std::same_as<decltype(*joined.begin()), std::tuple<ecs::Entity, Position&, Velocity&>>);
    expect(joined.size_hint() == 2, "view chooses the smaller second pool");
    std::vector<ecs::Entity> found;
    for (auto [entity, position, velocity] : joined) {
        found.push_back(entity);
        position.value += velocity.value;
    }
    expect(found == std::vector{common}, "view returns the exact intersection without duplicates");

    {
        const auto read = std::as_const(registry).view<Velocity, Position>();
        static_assert(std::same_as<decltype(*read.begin()), std::tuple<ecs::Entity, const Velocity&, const Position&>>);
        int matches = 0;
        for (auto [entity, velocity, position] : read) {
            expect(entity == common && velocity.value == 10 && position.value == 12,
                "view projects references in the requested type order");
            ++matches;
        }
        expect(read.size_hint() == 2 && matches == 1, "const view returns the same intersection");
    }

    registry.remove<Velocity>(common);
    const auto disjoint = registry.view<Position, Velocity>();
    expect(disjoint.begin() == disjoint.end(), "disjoint pools yield no matches");
    registry.remove<Velocity>(right);
    const auto empty = registry.view<Position, Velocity>();
    expect(empty.size_hint() == 0 && empty.begin() == empty.end(), "an existing empty pool yields no matches");
}

void test_traversal_guard() {
    ecs::Registry registry;
    const auto entity = registry.create();
    registry.emplace<Position>(entity, 7);
    ecs::EntityCommandBuffer commands;
    const auto view = registry.view<Position>();
    for (auto [current, position] : view) {
        int matches = 0;
        for (auto [id, value] : std::as_const(registry).view<Position>()) {
            expect(id == current && &value == &position, "nested traversal reads the same component");
            ++matches;
        }
        expect(matches == 1, "a read view can nest inside an active traversal");
        expect_throws<ecs::StructuralMutationError>([&] { registry.create(); }, "create is blocked in a view");
        expect_throws<ecs::StructuralMutationError>([&] { registry.destroy(current); }, "destroy is blocked in a view");
        expect_throws<ecs::StructuralMutationError>([&] { registry.remove<Position>(current); }, "remove is blocked in a view");
        expect_throws<ecs::StructuralMutationError>([&] { registry.emplace<Velocity>(current, 2); },
            "emplace is blocked in a view");
        ++position.value;
        commands.emplace<Velocity>(current, 8);
        expect_throws<ecs::StructuralMutationError>([&] { (void)commands.apply(registry); },
            "applying a buffer is blocked in a view");
        expect(commands.size() == 1 && !registry.has<Velocity>(current), "the queue is retained on rejection");
        if (current == entity) {
            break;
        }
    }

    auto from = view.begin();
    decltype(from) to;
    {
        auto moved = std::move(from);
        expect(from == view.end() && moved != view.end(), "move construction transfers traversal ownership");
        to = std::move(moved);
        expect(moved == view.end() && to != view.end(), "move assignment transfers traversal ownership");
    }
    auto copy = to;
    ++to;
    expect(to == view.end() && copy != view.end(), "a copied iterator maintains its own traversal");
    expect_throws<ecs::StructuralMutationError>([&] { registry.destroy(entity); }, "the last live iterator holds the guard");
    ++copy;

    const auto results = commands.apply(registry);
    expect(results.size() == 1 && results[0].is_applied(),
        "the queue applies after the last iterator finishes");
    expect(registry.get<Position>(entity).value == 8 && registry.get<Velocity>(entity).value == 8,
        "field updates and deferred changes take effect");
    expect(from == view.end(), "a moved-from iterator stays exhausted across structural changes");

    const auto const_view = std::as_const(registry).view<Position>();
    for (auto [current, position] : const_view) {
        expect(position.value == 8, "const traversal sees the updated value");
        expect_throws<ecs::StructuralMutationError>([&] { registry.destroy(current); },
            "a const view protects the original Registry as well");
    }
    expect(registry.destroy(entity), "a full traversal releases the guard");
}

void test_constructor_rollback() {
    ecs::Registry registry;
    const auto first = registry.create();
    const auto second = registry.create();
    expect_throws<std::runtime_error>([&] { registry.emplace<ThrowingComponent>(first, -1); },
        "construction error propagates when creating a pool");
    expect(registry.view<ThrowingComponent>().size_hint() == 0 && registry.valid(first),
        "failed first insertion publishes no component and keeps the entity alive");
    registry.emplace<ThrowingComponent>(first, 3);

    expect_throws<std::runtime_error>([&] { registry.emplace<ThrowingComponent>(second, -1); },
        "construction error propagates when growing a pool");
    expect(registry.try_get<ThrowingComponent>(second) == nullptr && registry.view<ThrowingComponent>().size_hint() == 1,
        "failed insertion rolls back the dense row and leaves sparse unpublished");
    expect(registry.get<ThrowingComponent>(first).value == 3, "existing data survives failed insertion");
    expect_throws<ecs::StructuralMutationError>([&] { registry.emplace<ReentrantComponent>(second, registry); },
        "a component constructor cannot reenter structural mutation");
    expect(!registry.has<ReentrantComponent>(second), "reentrant construction leaves no component");

    registry.emplace<ThrowingComponent>(second, 5);
    registry.remove<ThrowingComponent>(first);
    expect(registry.view<ThrowingComponent>().size_hint() == 1 && registry.get<ThrowingComponent>(second).value == 5,
        "retry and swap-and-pop work after rollback");
}

void test_command_result() {
    using ecs::CommandKind;
    using ecs::CommandResult;
    using ecs::CommandStatus;

    constexpr ecs::Entity entity{0, 1};
    const CommandResult success{CommandKind::Create, entity, CommandStatus::Applied};
    expect(success.is_applied() && !success.has_exception(), "successful result");
    success.rethrow_exception();

    const CommandResult rejected{CommandKind::Destroy, ecs::null_entity, CommandStatus::InvalidEntity};
    expect(!rejected.is_applied() && !rejected.has_exception(), "ordinary rejection is not an exception");
    rejected.rethrow_exception();

    expect_throws<std::invalid_argument>([&] {
        CommandResult{CommandKind::Emplace, entity, CommandStatus::Exception};
    }, "exception status requires an exception");
    expect_throws<std::invalid_argument>([&] {
        CommandResult{CommandKind::Emplace, entity, std::exception_ptr{}};
    }, "empty exception pointer is rejected");
    expect_throws<std::invalid_argument>([] {
        CommandResult{CommandKind::Create, ecs::null_entity, CommandStatus::Applied};
    }, "a successful command must have a target");

    const auto error = std::make_exception_ptr(std::runtime_error("construction failed"));
    const CommandResult failure{CommandKind::Emplace, entity, error};
    expect(!failure.is_applied() && failure.has_exception() && failure.exception == error
        && failure.status == CommandStatus::Exception, "failure preserves the original exception");
    expect_throws<std::runtime_error>([&] { failure.rethrow_exception(); }, "rethrow original type");
}

void test_command_order() {
    using ecs::CommandKind;
    using ecs::CommandStatus;
    ecs::Registry registry;
    const auto original = registry.create();
    const auto survivor = registry.create();
    registry.emplace<Position>(original, 19);

    ecs::EntityCommandBuffer commands;
    commands.destroy(original);
    commands.create(Position{42}, Label{std::make_unique<int>(11)});
    commands.emplace<Velocity>(original, 1);
    commands.remove<Position>(original);
    commands.destroy(original);
    commands.remove<Position>(survivor);
    int captured = 7;
    commands.emplace<Velocity>(survivor, captured);
    commands.emplace<Velocity>(survivor, 99);
    commands.create();
    captured = 100;

    expect(registry.valid(original) && !registry.has<Velocity>(survivor), "enqueue only records changes");
    const auto results = commands.apply(registry);
    constexpr std::array kinds{CommandKind::Destroy, CommandKind::Create, CommandKind::Emplace,
        CommandKind::Remove, CommandKind::Destroy, CommandKind::Remove, CommandKind::Emplace,
        CommandKind::Emplace, CommandKind::Create};
    constexpr std::array statuses{CommandStatus::Applied, CommandStatus::Applied, CommandStatus::InvalidEntity,
        CommandStatus::InvalidEntity, CommandStatus::InvalidEntity, CommandStatus::MissingComponent,
        CommandStatus::Applied, CommandStatus::DuplicateComponent, CommandStatus::Applied};

    expect(results.size() == statuses.size() && commands.empty(), "one result per command, queue consumed");
    for (std::size_t index = 0; index < results.size(); ++index) {
        expect(results[index].kind == kinds[index] && results[index].status == statuses[index] && !results[index].exception,
            "commands report their expected status in FIFO order");
    }

    const auto replacement = results[1].entity;
    expect(replacement != original && replacement.index == original.index, "deferred create returns the reused slot handle");
    expect(results[2].entity == original && results[3].entity == original, "diagnostics retain the target handle");
    expect(registry.get<Position>(replacement).value == 42 && *registry.get<Label>(replacement).value == 11,
        "created components are unaffected by stale operations");
    expect(!registry.has<Velocity>(replacement), "stale add cannot mutate the replacement");
    expect(registry.get<Velocity>(survivor).value == 7, "deferred constructor arguments are captured by value");
    expect(registry.valid(results.back().entity), "an empty component set can be created");
    expect(commands.apply(registry).empty(), "a consumed queue does not run twice");

    commands.remove<Velocity>(survivor);
    commands.remove<Velocity>(survivor);
    const auto removals = commands.apply(registry);
    expect(removals.size() == 2 && removals[0].status == CommandStatus::Applied
        && removals[1].status == CommandStatus::MissingComponent && !registry.has<Velocity>(survivor),
        "repeated deferred removal diagnoses the missing component");
}

void test_command_rollback() {
    using ecs::CommandStatus;
    ecs::Registry registry;
    const auto survivor = registry.create();
    registry.emplace<Position>(survivor, 8);

    ecs::EntityCommandBuffer commands;
    commands.create(Position{31}, Velocity{7}, Position{13});
    commands.emplace<ThrowingComponent>(survivor, -2);
    commands.create(Velocity{97});
    commands.emplace<ThrowingComponent>(survivor, 3);
    const auto results = commands.apply(registry);

    expect(results.size() == 4 && commands.empty(), "commands continue after a failed create and emplace");
    expect(results[0].status == CommandStatus::DuplicateComponent && results[0].entity == ecs::null_entity,
        "a failed create reports its error and publishes no handle");
    expect(results[1].status == CommandStatus::Exception && results[1].has_exception(),
        "a failed deferred constructor retains its exception");
    expect_throws<std::runtime_error>([&] { results[1].rethrow_exception(); },
        "the diagnostic exception is the original constructor error");
    expect(results[2].is_applied() && results[3].is_applied(),
        "subsequent commands succeed after failures");

    const auto created = results[2].entity;
    expect(created == ecs::Entity{survivor.index + 1, survivor.generation + 1}, "failed create releases and invalidates its slot");
    expect(!registry.has<Position>(created) && registry.view<Position>().size_hint() == 1 && registry.view<Velocity>().size_hint() == 1,
        "failed create removes the entire partially inserted component set");
    expect(registry.get<Position>(survivor).value == 8 && registry.get<Velocity>(created).value == 97,
        "rollback preserves the existing data and allows clean reuse");
    expect(registry.get<ThrowingComponent>(survivor).value == 3, "deferred emplace can be retried after failure");
}

struct StableValue {
    using StableStorage = void;
    using SnapshotStorage = void;

    int value;

    explicit StableValue(int initial) : value(initial) {
        if (initial < 0) throw std::runtime_error("invalid stable component");
    }
};

struct SnapshotProbe {
    using SnapshotStorage = void;

    ecs::Registry* owner;
    explicit SnapshotProbe(ecs::Registry& registry) : owner(&registry) {}
    SnapshotProbe(SnapshotProbe&&) noexcept = default;
    SnapshotProbe& operator=(SnapshotProbe&&) noexcept = default;
    SnapshotProbe(const SnapshotProbe& source) : owner(source.owner) { owner->create(); }
};

void test_stable_storage() {
    ecs::Registry registry;
    const auto first = registry.create();
    auto* retained = &registry.emplace<StableValue>(first, 7);
    std::vector<ecs::Entity> ids;
    for (int i = 0; i < 2048; ++i) {
        ids.push_back(registry.create());
        registry.emplace<StableValue>(ids.back(), i);
    }
    expect(retained == &registry.get<StableValue>(first), "growth preserves address");

    auto* last = &registry.get<StableValue>(ids.back());
    registry.destroy(ids[5]);
    expect(last == &registry.get<StableValue>(ids.back()) && last->value == 2047, "erase keeps moved row valid");
    const auto reused = registry.create();
    expect_throws<std::runtime_error>([&] { registry.emplace<StableValue>(reused, -1); }, "throw in recycled slot");
    expect(!registry.has<StableValue>(reused), "failed construction publishes no row");
    registry.emplace<StableValue>(reused, 100);
    registry.destroy(ids[8]);
    registry.emplace<Label>(first, std::make_unique<int>(11));
    expect_throws<std::logic_error>([&] { registry.snapshot(); }, "snapshot requires explicit opt-in");
    registry.remove<Label>(first);

    auto copy = registry.snapshot();
    copy->get<StableValue>(first).value = 9;
    expect(retained->value == 7 && !copy->valid(ids[5]), "copied components and generations are independent");
    expect(copy->get<StableValue>(reused).value == 100 && copy->create() == registry.create(), "free list preserved");
    registry.emplace<SnapshotProbe>(first, registry);
    expect_throws<ecs::StructuralMutationError>([&] { registry.snapshot(); }, "copy cannot change source registry");
    expect(registry.destroy(first), "exception releases traversal guard");
}

} // namespace

int main() {
    struct Test {
        const char* name;
        void (*run)();
    };
    const std::array tests{
        Test{"entity lifecycle", test_lifecycle},
        Test{"generation retirement", test_generation_retirement},
        Test{"sparse set", test_sparse_set},
        Test{"stable storage and snapshots", test_stable_storage},
        Test{"view intersection and const access", test_view},
        Test{"view mutation guard", test_traversal_guard},
        Test{"constructor rollback", test_constructor_rollback},
        Test{"command result invariants", test_command_result},
        Test{"command ordering and diagnostics", test_command_order},
        Test{"command rollback", test_command_rollback},
    };

    int failed = 0;
    for (const auto& test : tests) {
        try {
            test.run();
            std::cout << "[OK]   " << test.name << '\n';
        } catch (const TestFailure& failure) {
            std::cerr << "[FAIL] " << test.name << " at line " << failure.location.line()
                      << " - " << failure.message << '\n';
            ++failed;
        } catch (const std::exception& error) {
            std::cerr << "[FAIL] " << test.name << " - unexpected exception: " << error.what() << '\n';
            ++failed;
        } catch (...) {
            std::cerr << "[FAIL] " << test.name << " - unexpected non-standard exception\n";
            ++failed;
        }
    }
    return failed == 0 ? 0 : 1;
}
