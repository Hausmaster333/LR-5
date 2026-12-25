#pragma once

#include <ecs/ecs.hpp>
#include "sim/world/dynamic_objects.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace sim {

// Индекс хранит handles с поколением. Представления хранят только ссылки на компоненты.
class WorldRegistry {
    private:
        std::unique_ptr<ecs::Registry> registry = std::make_unique<ecs::Registry>();
        std::unordered_map<std::uint32_t, ecs::Entity> entities;
        std::vector<ecs::Entity>* staged_entities{};
        void revoke(ecs::Entity entity);

    public:
        class Insertion {
            private:
                WorldRegistry& owner;
                std::vector<ecs::Entity> staged;
                bool committed{};

            public:
                explicit Insertion(WorldRegistry& world);
                Insertion(const Insertion&) = delete;
                Insertion& operator=(const Insertion&) = delete;
                ~Insertion();
                void commit() noexcept { committed = true; }
        };

        WorldRegistry() = default;
        WorldRegistry(const WorldRegistry& other);
        // Представления и открытая вставка хранят адрес владельца.
        // При переносе сессии перемещается только unique_ptr в WorldState.
        WorldRegistry(WorldRegistry&&) = delete;
        WorldRegistry& operator=(WorldRegistry&&) = delete;

        ecs::Entity resolve(std::uint32_t id) const noexcept;
        const std::uint32_t& identity_of(ecs::Entity entity) const noexcept;
        ecs::Entity create(std::uint32_t id);
        void destroy(std::uint32_t id);
        void destroy(ecs::Entity entity);
        ecs::Entity create_module();

        template <class T, class... Args>
        T& emplace(ecs::Entity entity, Args&&... args);

        template <class T>
        T& get(ecs::Entity entity);

        template <class T>
        const T& get(ecs::Entity entity) const;

        template <class T>
        T* try_get(ecs::Entity entity) noexcept;

        template <class T>
        const T* try_get(ecs::Entity entity) const noexcept;

        template <class T>
        bool remove(ecs::Entity entity);

        template <class T>
        void remove_all();

        template <class... Components>
        auto view() &;

        template <class... Components>
        auto view() const &;

        template <bool ReadOnly>
        using Access = ObjectField<ReadOnly, WorldRegistry>;

        template <bool ReadOnly>
        static BodyView<ReadOnly> body(Access<ReadOnly>& owner, ecs::Entity entity);

        template <bool ReadOnly>
        static BodyView<ReadOnly> body(ObjectField<ReadOnly, Kinematics>& motion,
            ObjectField<ReadOnly, RigidBody>& mass);

        void add_body(ecs::Entity entity, const RigidBody2D& body, Vec2 previous_position);
};

template <class Description, template <bool> class View>
class ObjectCollection {
    private:
        static constexpr bool flight_projection = requires(View<false> view) { view.read_projection; };
        using StoredWrite = std::conditional_t<flight_projection, std::unique_ptr<View<false>>, View<false>>;

        struct Entry {
            ecs::Entity entity;
            WorldRegistry* owner;
            StoredWrite write;
            View<true> read;
        };

        std::vector<std::unique_ptr<Entry>> order;
        std::unordered_map<std::uint32_t, Entry*> by_slot;

        template <bool ReadOnly>
        static View<ReadOnly> project(WorldRegistry::Access<ReadOnly>& owner, ecs::Entity entity);

        static void publish(WorldRegistry& owner, ecs::Entity entity, Description object);
        static View<false>& stable_write(Entry& entry);
        void index(WorldRegistry& owner, ecs::Entity entity);

    public:
        template <bool ReadOnly>
        class Iterator {
            private:
                using Base = typename std::vector<std::unique_ptr<Entry>>::const_iterator;
                Base position;

            public:
                using value_type = View<ReadOnly>;
                using reference = ObjectField<ReadOnly, value_type>&;
                using pointer = ObjectField<ReadOnly, value_type>*;
                using difference_type = std::ptrdiff_t;
                using iterator_category = std::forward_iterator_tag;

                Iterator() = default;
                explicit Iterator(Base where) : position(where) {}
                reference operator*() const;
                pointer operator->() const;
                Iterator& operator++();
                Iterator operator++(int);
                bool operator==(const Iterator&) const = default;
        };

        using ReadIterator = Iterator<true>;
        using WriteIterator = Iterator<false>;

        ReadIterator begin() const { return ReadIterator{order.begin()}; }
        ReadIterator end() const { return ReadIterator{order.end()}; }
        WriteIterator begin() { return WriteIterator{order.begin()}; }
        WriteIterator end() { return WriteIterator{order.end()}; }

        std::size_t size() const noexcept { return order.size(); }
        bool empty() const noexcept { return order.empty(); }
        const View<true>& at(std::size_t position) const { return order.at(position)->read; }
        View<false>& at(std::size_t position) { return stable_write(*order.at(position)); }
        const View<true>& front() const { return order.front()->read; }
        const View<true>& back() const { return order.back()->read; }
        const View<true>& operator[](std::size_t position) const { return order[position]->read; }
        View<false>& operator[](std::size_t position) { return stable_write(*order[position]); }

        const View<true>* find(ecs::Entity entity) const noexcept;
        View<false>* find(ecs::Entity entity);
        std::optional<View<false>> write_view(ecs::Entity entity);
        void insert(WorldRegistry& owner, Description object) requires requires { object.id; };
        void insert_registered(WorldRegistry& owner, ecs::Entity entity, Description object) requires requires { object.id; };
        void index_registered(WorldRegistry& owner, ecs::Entity entity) { index(owner, entity); }
        void unindex(ecs::Entity entity) noexcept;
        void restore(WorldRegistry& owner, const ObjectCollection& source);

        template <class Predicate>
        void erase_if(WorldRegistry& owner, Predicate remove);
};

template <>
void ObjectCollection<Asteroid, AsteroidView>::publish(WorldRegistry&, ecs::Entity, Asteroid);
template <>
template <>
AsteroidWrite ObjectCollection<Asteroid, AsteroidView>::project<false>(WorldRegistry&, ecs::Entity);
template <>
template <>
AsteroidRead ObjectCollection<Asteroid, AsteroidView>::project<true>(const WorldRegistry&, ecs::Entity);

template <>
template <>
MissileWrite ObjectCollection<MissileSeries, MissileView>::project<false>(WorldRegistry&, ecs::Entity);
template <>
template <>
MissileRead ObjectCollection<MissileSeries, MissileView>::project<true>(const WorldRegistry&, ecs::Entity);

template <>
template <>
ProjectileWrite ObjectCollection<ProjectileSeries, ProjectileView>::project<false>(WorldRegistry&, ecs::Entity);
template <>
template <>
ProjectileRead ObjectCollection<ProjectileSeries, ProjectileView>::project<true>(const WorldRegistry&, ecs::Entity);

} // namespace sim

#include "sim/world/world_registry.tpp"
