#pragma once

#include "ecs/component_pool.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <tuple>
#include <type_traits>
#include <utility>

namespace ecs {

class Registry;

// Обходит минимальный пул и выдаёт только сущности со всеми компонентами Ts.
template <bool IsConst, Component... Ts>
class View {
    private:
        friend class Registry;

        template <class T>
        using MaybeConst = std::conditional_t<IsConst, const T, T>;

        using RegistryType = MaybeConst<Registry>;
        using Pools = std::tuple<MaybeConst<ComponentPool<Ts>>*...>;
        using PoolAddresses = std::array<const ComponentPoolBase*, sizeof...(Ts)>;
        using Columns = std::index_sequence_for<Ts...>;

        RegistryType* registry;

        explicit View(RegistryType& owner) noexcept;

        static Pools find_pools(RegistryType& owner) noexcept;
        static PoolAddresses pool_addresses(const Pools& pools) noexcept;
        static const ComponentPoolBase* smallest_pool(const PoolAddresses& pools) noexcept;

    public:
        class Iterator {
            public:
                using iterator_concept = std::forward_iterator_tag;
                using value_type = std::tuple<Entity, MaybeConst<Ts>&...>;
                using difference_type = std::ptrdiff_t;

                Iterator() = default;

                value_type operator*() const noexcept;
                Iterator& operator++() noexcept;
                Iterator operator++(int) noexcept;
                bool operator==(const Iterator& other) const noexcept;
                bool operator==(std::default_sentinel_t) const noexcept;

            private:
                friend class View;

                typename RegistryType::Traversal traversal;
                Pools pools{};
                PoolAddresses addresses{};
                const ComponentPoolBase* driver = nullptr;
                std::size_t offset = 0;
                std::array<std::uint32_t, sizeof...(Ts)> positions{};

                explicit Iterator(RegistryType& owner);

                template <std::size_t... Indices>
                value_type row(std::index_sequence<Indices...>) const noexcept;

                bool matches(Entity entity) noexcept;
                void advance_to_match() noexcept;
        };

        Iterator begin() const;
        std::default_sentinel_t end() const noexcept;

        // Размер минимального пула до проверки остальных компонентов.
        std::size_t size_hint() const;
};

} // namespace ecs

#include "ecs/view.tpp"
