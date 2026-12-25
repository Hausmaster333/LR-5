#include "scenarios/frontier_models.hpp"
#include "support/fleet_setup.hpp"
#include <sim/world/frontier.hpp>
#include <sim/flight/equipment.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <numeric>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#endif

namespace {

double peak_mib() {
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS counters{};
    if (!GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters))) return -1;
    return double(counters.PeakWorkingSetSize) / 1048576;
#else
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage)) return -1;
#ifdef __APPLE__
    return double(usage.ru_maxrss) / 1048576;
#else
    return double(usage.ru_maxrss) / 1024;
#endif
#endif
}

// Первую базу занимают перевозчики. Остальные порты регулярно запрашивают локальную разведку.
class MixedWorkload {
    private:
        struct Survey {
            std::uint32_t ship;
            std::uint32_t beacon;
        };

        std::vector<Survey> scouts;
        std::vector<std::uint64_t> orders;
        std::uint32_t sequence{};
        std::size_t issued{};
        std::size_t busy{};

        void assign(sim::Frontier& scene, Survey survey) {
            if (sequence == std::numeric_limits<std::uint32_t>::max())
                throw std::overflow_error("survey task IDs exhausted");
            sim::CivilianTask task{};
            task.id = ++sequence;
            task.role = agents::Role::Scout;
            task.local_charts = true;
            task.objectives = {survey.beacon};
            if (!scene.civilians().assign(survey.ship, std::move(task), survey.beacon))
                throw std::runtime_error("local assignment failed");
        }

    public:
        void prepare(sim::Frontier& scene, bool mixed) {
            const auto& ports = scene.outposts();
            for (std::size_t i = mixed ? 1 : 0; i < ports.size(); ++i) {
                for (auto ship : ports[i].ships) {
                    const Survey survey{ship, ports[i].beacon};
                    assign(scene, survey);
                    if (mixed) scouts.push_back(survey);
                }
            }
            if (!mixed) return;
            const auto& ships = ports.front().ships;
            if (ships.empty() || scouts.empty()) throw std::invalid_argument("mixed requires haulers and scouts");
            const auto miner = ships.front();
            auto remaining = std::uint64_t{scene.world().find_spacecraft(miner)->cargo_capacity_lots} * ships.size();
            for (auto deposit : scene.survey(miner)) {
                const auto amount = std::min(remaining, scene.observation(miner, deposit)->remaining);
                if (amount && scene.extract(miner, deposit, amount)) remaining -= amount;
                if (!remaining) break;
            }
            if (remaining) throw std::runtime_error("insufficient starting resources");
            for (std::size_t i = 0; i < ships.size(); ++i)
                orders.push_back(scene.request_supply(ships[i], ports[1 + i % (ports.size() - 1)].depot));
        }

        void update(sim::Frontier& scene) {
            const auto tick = scene.world().tick();
            if (tick < travel::ticks_per_second) return;
            // Один запрос на корабль в секунду, равномерно по фазам. Текущую задачу не прерываем.
            for (auto i = tick % travel::ticks_per_second; i < scouts.size(); i += travel::ticks_per_second) {
                if (!scene.civilians().complete(scouts[i].ship)) {
                    ++busy;
                    continue;
                }
                assign(scene, scouts[i]);
                ++issued;
            }
        }

        void report(sim::Frontier& scene) const {
            std::size_t queued{}, loaded{}, delivered{}, reserved{}, failed{};
            for (auto id : orders) {
                switch (scene.civilians().delivery_order(id)->status) {
                    case sim::DeliveryStatus::Queued: ++queued; break;
                    case sim::DeliveryStatus::Reserved: ++reserved; break;
                    case sim::DeliveryStatus::InCargo: ++loaded; break;
                    case sim::DeliveryStatus::Delivered: ++delivered; break;
                    default: ++failed; break;
                }
            }
            std::cout << " reissued=" << issued << " busy=" << busy << " orders=" << orders.size()
                      << " queued=" << queued << " reserved=" << reserved << " loaded=" << loaded
                      << " delivered=" << delivered << " failed=" << failed;
        }
};

// Измеряем каталог и экземпляры отдельно от генерации систем, регистрации агентов и первого тика.
void measure_models(std::size_t count) {
    using Clock = std::chrono::steady_clock;
    using Ms = std::chrono::duration<double, std::milli>;
    if (!count || count > std::numeric_limits<std::uint32_t>::max() / 2)
        throw std::invalid_argument("invalid model batch size");
    const auto start = Clock::now();
    const auto models = scenarios::frontier_models(8, true);
    const auto built = Clock::now();
    sim::WorldRegistry world;
    const auto spawn = [&](std::size_t offset) {
        for (std::size_t i = 1; i <= count; ++i)
            models.catalog->spawn(world, models.carrier, static_cast<std::uint32_t>(offset + i), 1, {});
    };
    const auto ready = Clock::now();
    spawn(0);
    const auto first = Clock::now();
    spawn(count);
    const auto second = Clock::now();
    std::size_t roots = 0, modules = 0;
    for (auto [entity, ref] : world.view<sim::PrototypeRef>()) {
        if (world.try_get<sim::Attachment>(entity)) ++modules;
        else ++roots;
    }
    if (roots != 2 * count || modules != roots * models.catalog->installations(models.carrier).size())
        throw std::logic_error("incomplete carrier assembly");
    std::cout << "mode=models batch=" << count << " catalog_ms=" << Ms(built - start).count()
              << " first_ms=" << Ms(first - ready).count() << " repeat_ms=" << Ms(second - first).count()
              << " roots=" << roots << " modules=" << modules << " models=" << models.catalog->matching<>().size()
              << " peak_mib=" << peak_mib() << '\n';
}

} // namespace

int main(int argc, char** argv) {
    try {
        using Clock = std::chrono::steady_clock;
        using Ms = std::chrono::duration<double, std::milli>;
        sim::UniversePlan plan;
        plan.seed = 123;
        plan.galaxies.push_back({1, "Scale", {}, {sim::GalaxyShape::Disk, 1000, 1}, 0, 1000});
        sim::SettlementPlan settings;
        constexpr std::uint32_t capacity = 8;
        settings.settlements = argc > 6 ? std::stoul(argv[6]) : 100;
        settings.reach_ly = 160;
        settings.fleet = argc > 1 ? std::stoul(argv[1]) : 10000;
        const auto ticks = argc > 2 ? std::stoul(argv[2]) : 200;
        if (!ticks) throw std::invalid_argument("ticks must be positive");
        const std::string mode = argc > 4 ? argv[4] : "survey";
        if (mode == "models") {
            measure_models(*settings.fleet);
            return 0;
        }
        if (mode == "mixed") {
            if (settings.settlements < 2 || *settings.fleet > 9000ULL * settings.settlements)
                throw std::invalid_argument("invalid mixed fleet or port count");
            const auto haulers = (*settings.fleet + settings.settlements - 1) / settings.settlements;
            settings.demand = static_cast<std::uint32_t>(haulers * capacity);
        }
        if (mode == "autonomous") settings.start = sim::FleetStart::Autonomous;
        else if (mode != "parked" && mode != "local" && mode != "mixed" && mode != "survey" && mode != "delivery")
            throw std::invalid_argument("expected autonomous, survey, parked, local, mixed, models or delivery");
        if (argc > 3) settings.scout_interval = std::stoul(argv[3]);
        if (argc > 7) settings.idle_scout_sleep = std::stoul(argv[7]) != 0;
        if (argc > 8) settings.record_history = std::stoul(argv[8]) != 0;
        const auto warmup = argc > 5 ? std::stoul(argv[5]) : 0;
        const auto start = Clock::now();
        settings.models = scenarios::frontier_models(capacity, false);
        sim::Frontier scene(plan, settings);
        if (mode == "survey") fleet_setup::survey(scene);
        if (mode == "delivery") fleet_setup::delivery(scene, settings.demand);
        MixedWorkload workload;
        if (mode == "local" || mode == "mixed") workload.prepare(scene, mode == "mixed");
        const auto loaded = Clock::now();
        for (std::size_t tick = 0; tick < warmup; ++tick) {
            if (mode == "mixed") workload.update(scene);
            scene.step();
        }
        std::size_t completed_at_start = 0;
        for (const auto& port : scene.outposts())
            for (auto id : port.ships) completed_at_start += scene.civilians().complete(id);
        const auto prior = scene.civilians().stats().selected;
        std::vector<double> samples;
        std::vector<double> physics;
        std::vector<double> decisions;
        samples.reserve(ticks);
        physics.reserve(ticks);
        decisions.reserve(ticks);
        std::size_t over = 0;
        for (std::size_t i = 0; i < ticks; ++i) {
            const auto t = Clock::now();
            if (mode == "mixed") workload.update(scene);
            Clock::time_point middle;
            scene.step({}, &middle);
            const auto after = Clock::now();
            const auto ms = Ms(after - t).count();
            physics.push_back(Ms(after - middle).count());
            decisions.push_back(Ms(middle - t).count());
            samples.push_back(ms);
            over += ms > 1000.0 / travel::ticks_per_second;
        }
        std::ranges::sort(samples);
        std::ranges::sort(physics);
        std::ranges::sort(decisions);
        const auto percentile = [&](std::size_t p) { return samples[(samples.size() * p - 1) / 100]; };
        std::size_t active = 0, away = 0, done = 0, waiting = 0;
        std::size_t preparing = 0, exiting = 0, cooldown = 0;
        double position_sum = 0;
        for (const auto& port : scene.outposts()) {
            for (auto id : port.ships) {
                const auto* actor = scene.world().find_spacecraft(id);
                active += actor->warp_drive.active();
                preparing += actor->warp_drive.execution.state == sim::WarpState::Preparing ||
                    actor->warp_drive.execution.state == sim::WarpState::Opening;
                exiting += actor->warp_drive.execution.state == sim::WarpState::Exiting;
                cooldown += actor->warp_drive.execution.state == sim::WarpState::Cooldown;
                waiting += actor->warp_drive.execution.issue == sim::WarpIssue::WaitingExit;
                away += !actor->physically_present();
                done += scene.civilians().complete(id);
                position_sum += actor->body.position.x + actor->body.position.y;
            }
        }
        const auto mean = std::accumulate(samples.begin(), samples.end(), 0.0) / ticks;
        std::cout << "mode=" << mode << " active=" << active << " transit=" << away
                  << " preparing_or_opening=" << preparing << " exiting=" << exiting << " cooldown=" << cooldown
                  << " waiting_exit=" << waiting << " warmup=" << warmup << " completed_at_start=" << completed_at_start
                  << " completed=" << done << " position_sum=" << std::hexfloat << position_sum
                  << std::defaultfloat << " seed=123 systems=1000 ports=" << settings.settlements << " ships=" << *settings.fleet
                  << " history=" << settings.record_history << " idle_sleep=" << settings.idle_scout_sleep << " interval=" << settings.scout_interval << " ticks=" << ticks << " init_ms=" << Ms(loaded - start).count()
                  << " mean_ms=" << mean << " peak_mib=" << peak_mib() << " p50_ms=" << percentile(50)
                  << " p95_ms=" << percentile(95) << " p99_ms=" << percentile(99) << " max_ms=" << samples.back()
                  << " physics_p50=" << physics[(ticks - 1) / 2] << " ai_p50=" << decisions[(ticks - 1) / 2]
                  << " over_budget=" << over << " selected=" << scene.civilians().stats().selected - prior
                  << " deferred_systems=" << scene.world().deferred_system_count();
        if (mode == "mixed") workload.report(scene);
        std::cout << '\n';
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
