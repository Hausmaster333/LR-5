#pragma once

#include "sim/simulation.hpp"

#include <algorithm>
#include <unordered_map>
#include <semaphore>
#include <span>
#include <system_error>
#include <thread>
#include <memory>
#include <vector>

namespace sim {

// Координаты источников общие для всех свободных тел на двух границах шага.
// Кадр живёт один шаг и не хранит ссылок на компоненты между шагами.
struct Simulation::GravityFrame {
    private:
        struct Source {
            Vec2 start;
            Vec2 end;
            double parameter;
            double radius_squared;
        };

        struct Flight {
            Kinematics& motion;
            RigidBody& mass;
            PreviousTransform& previous;
            const std::vector<Source>& field;
        };

        // Рабочий поток получает только непересекающийся участок полётов.
        // К реестру, индексу систем и очередям событий обращается основной поток.
        class Worker {
            private:
                std::binary_semaphore ready{0};
                std::binary_semaphore finished{0};
                std::span<const Flight> batch;
                double step{};
                std::jthread thread;

                void run(std::stop_token stop) {
                    for (;;) {
                        ready.acquire();
                        if (stop.stop_requested()) return;
                        advance(batch, step);
                        batch = {};
                        finished.release();
                    }
                }

            public:
                Worker() : thread([this](std::stop_token stop) { run(stop); }) {}

                ~Worker() {
                    thread.request_stop();
                    ready.release();
                }

                void submit(std::span<const Flight> part, double time_step) {
                    batch = part;
                    step = time_step;
                    ready.release();
                }

                void wait() { finished.acquire(); }
        };

        static auto start_workers() {
            std::vector<std::unique_ptr<Worker>> result;
            const auto lanes = std::min(4U, std::thread::hardware_concurrency());
            for (unsigned i = 1; i < lanes; ++i) {
                try {
                    result.push_back(std::make_unique<Worker>());
                } catch (const std::system_error&) {
                    // Уже запущенные потоки и вызывающий поток обработают весь диапазон.
                    break;
                }
            }
            return result;
        }

        static constexpr std::size_t minimum_batch = 10000;
        std::vector<Flight> flights;
        const Simulation& simulation;
        double dt;
        std::unordered_map<std::uint32_t, std::vector<Source>> fields;

        const std::vector<Source>& sources(std::uint32_t id) {
            auto [entry, inserted] = fields.try_emplace(id);
            auto& field = entry->second;
            if (!inserted) return field;
            const auto* system = simulation.find_star_system(id);
            if (!system) return field;
            const auto start_time = simulation.clock.time();
            const auto end_time = start_time + dt;
            const auto* end = end_time == simulation.orbits.published_time() ? nullptr :
                &simulation.predicted_positions(*system, end_time);
            field.reserve(system->celestial_bodies.size());
            std::size_t i = 0;
            for (const auto& body : system->celestial_bodies) {
                const auto next = end ? (*end)[i] : body.body.position;
                ++i;
                if (body.type == CelestialBodyType::AsteroidBelt || body.mass <= 0 ||
                    simulation.disabled_gravity_sources.contains(body.id)) continue;
                field.push_back({body.body.position, next, constants::gravitational_constant * body.mass,
                    body.radius * body.radius});
            }
            return field;
        }

        static void advance(std::span<const Flight> batch, double step) noexcept {
            for (const auto& flight : batch) {
                integrate_field(WorldRegistry::body<false>(flight.motion, flight.mass),
                    flight.previous, flight.field, step);
            }
        }

    public:
        GravityFrame(const Simulation& world, double time_step) : simulation(world), dt(time_step) {
            if (world.spacecraft_list.size() >= minimum_batch)
                flights.reserve(world.spacecraft_list.size());
        }

        void free_flight(Kinematics& motion, RigidBody& mass, PreviousTransform& previous, std::uint32_t system) {
            if (!flights.capacity()) integrate(WorldRegistry::body<false>(motion, mass), previous, system);
            else flights.push_back({motion, mass, previous, sources(system)});
        }

        // Барьер перед манёвром и выходом из фазы. Потоки переиспользуются между
        // шагами одного вызывающего потока и не удерживают ссылок на мир после wait().
        void flush() {
            if (flights.empty()) return;
            if (flights.size() < minimum_batch) {
                advance(flights, dt);
            } else {
                static thread_local auto workers = start_workers();
                std::span<const Flight> remaining = flights;
                const auto block = remaining.size() / (workers.size() + 1);
                for (auto& worker : workers) {
                    worker->submit(remaining.first(block), dt);
                    remaining = remaining.subspan(block);
                }
                advance(remaining, dt);
                for (auto& worker : workers) worker->wait();
            }
            flights.clear();
        }

        static Vec2 contribution(Vec2 delta, double parameter, double radius_squared) {
            const double squared = delta.length_squared();
            if (squared <= 1e-18) return {};
            return delta.normalized() * (parameter / std::max(squared, radius_squared));
        }

        void integrate(BodyView<false> body, PreviousTransform& previous, std::uint32_t system) {
            integrate_field(body, previous, sources(system), dt);
        }

    private:
        static void integrate_field(BodyView<false> body, PreviousTransform& previous,
            const std::vector<Source>& field, double dt) noexcept {
            previous = {body.position, body.angle};
            Vec2 before;
            for (const auto& source : field)
                before += contribution(source.start - body.position, source.parameter, source.radius_squared);
            const auto predicted = predicted_position(body, dt, before);
            Vec2 after;
            for (const auto& source : field)
                after += contribution(source.end - predicted, source.parameter, source.radius_squared);
            body.integrate_velocity_verlet(dt, before, after);
        }
};

} // namespace sim
