#include <ecs/ecs.hpp>

#include <array>
#include <cstdint>
#include <iostream>
#include <map>
#include <random>
#include <stdexcept>
#include <vector>

namespace {

struct Value { int number; };
struct Delta { int number; };

using Table = std::map<ecs::Entity, int>;

void require(bool ok, const char* message) {
    if (!ok) {
        throw std::runtime_error(message);
    }
}

template<class T>
void check_pool(const ecs::Registry& registry, const Table& expected) {
    Table actual;
    for (auto [entity, component] : registry.view<T>()) {
        require(registry.valid(entity), "dead entity in pool");
        require(&component == registry.try_get<T>(entity), "view and lookup disagree");
        require(actual.emplace(entity, component.number).second, "duplicate entity in pool");
    }
    require(actual == expected, "pool differs from reference");
}

// The reference model has no sparse arrays, swap-and-pop or recycled keys.
void run(std::uint32_t seed) {
    std::mt19937 random(seed);
    ecs::Registry registry;
    std::array<ecs::Entity, 256> slots{};
    std::vector<ecs::Entity> stale;
    Table values;
    Table deltas;
    for (int step = 0; step < 30000; ++step) {
        auto& e = slots[random() % slots.size()];
        const int n = static_cast<int>(random() % 1000);
        if (e == ecs::null_entity) {
            e = registry.create();
            require(registry.valid(e), "invalid new handle");
        } else {
            switch (random() % 8) {
            case 0:
                require(registry.destroy(e), "destroy live entity");
                values.erase(e);
                deltas.erase(e);
                stale.push_back(e);
                e = ecs::null_entity;
                break;
            case 1:
            case 2:
                if (values.emplace(e, n).second) {
                    registry.emplace<Value>(e, Value{n});
                } else {
                    registry.get<Value>(e).number = values.at(e) = n;
                }
                break;
            case 3:
                require(registry.remove<Value>(e) == (values.erase(e) != 0), "remove value");
                break;
            case 4:
                require(registry.remove<Delta>(e) == (deltas.erase(e) != 0), "remove delta");
                break;
            case 5:
            case 6:
                if (deltas.emplace(e, n).second) {
                    registry.emplace<Delta>(e, Delta{n});
                }
                break;
            case 7:
                require(registry.has<Value>(e) == values.contains(e), "value membership");
                require(registry.has<Delta>(e) == deltas.contains(e), "delta membership");
                break;
            }
        }

        if (step % 100 != 99) {
            continue;
        }
        Table joined;
        for (auto [id, value, delta] : registry.view<Value, Delta>()) {
            value.number += delta.number;
            require(joined.emplace(id, value.number).second, "duplicate join");
        }
        Table expected;
        for (auto& [id, number] : values) {
            if (auto it = deltas.find(id); it != deltas.end()) {
                number += it->second;
                expected.emplace(id, number);
            }
        }
        require(joined == expected, "intersection differs from reference");
        check_pool<Value>(registry, values);
        check_pool<Delta>(registry, deltas);
        for (auto id : slots) {
            require(registry.valid(id) == (id != ecs::null_entity), "slot validity");
        }
        for (auto id : stale) {
            require(!registry.valid(id) && !registry.destroy(id) && !registry.remove<Value>(id)
                    && !registry.try_get<Delta>(id), "stale handle accepted");
        }
    }
}

} // namespace

int main() {
    for (auto seed : {17u, 42u, 20261213u}) {
        try {
            run(seed);
        } catch (const std::exception& error) {
            std::cerr << "seed=" << seed << ": " << error.what() << '\n';
            return 1;
        }
    }
}
