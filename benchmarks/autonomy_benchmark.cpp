#include <scenarios/generated_session.hpp>

#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
    auto session = scenarios::generated_session(argc > 2 ? std::stoull(argv[2]) : 123);
    auto& scene = *session;
    const auto seconds = argc > 1 ? std::stoull(argv[1]) : 3600ULL;
    if (!seconds) throw std::invalid_argument("expected a positive duration");
    const auto start = std::chrono::steady_clock::now();
    for (std::uint64_t elapsed = 0; elapsed < seconds; ++elapsed) {
        const auto second = elapsed + 1;
        for (travel::Tick i = 0; i < travel::ticks_per_second; ++i) scene.step();
        const auto& stats = scene.stats();
        std::uint64_t stock = 0;
        for (const auto& [id, depot] : scene.civilians().depots()) {
            if (depot.reserved_out > depot.stock || depot.stock + depot.reserved_in > depot.capacity)
                throw std::logic_error("broken reservation");
            stock += depot.stock;
        }
        if (stock + stats.in_cargo + stats.consumed + scene.civilians().cargo_lost() != stats.mined)
            throw std::logic_error("unbalanced cargo");
        if (second % 60 == 0 || second == seconds)
            std::cout << second << " s, mined=" << stats.mined << " stock=" << stock
                      << " consumed=" << stats.consumed << " surveyed=" << stats.surveyed
                      << " delivered=" << stats.delivered << " rejected=" << stats.rejected
                      << " active=" << stats.active_orders << " cargo=" << stats.in_cargo
                      << " lost=" << scene.civilians().cargo_lost() << " elapsed="
                      << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
                      << std::endl;
    }
}
