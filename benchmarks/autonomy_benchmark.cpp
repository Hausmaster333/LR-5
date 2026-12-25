#include <scenarios/generated_session.hpp>

#include <algorithm>
#include <vector>
#include <chrono>
#include <set>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

namespace {

void print_profile(std::vector<double>& samples) {
    std::ranges::sort(samples);
    std::cout << "steps=" << samples.size() << " median_ms=" << samples[samples.size() / 2]
              << " p95_ms=" << samples[samples.size() * 95 / 100]
              << " over_budget=" << (samples.end() - std::upper_bound(samples.begin(), samples.end(), 1000.0 / travel::ticks_per_second))
              << std::endl;
}

void measure_step(sim::Frontier& scene, std::vector<double>& samples) {
    const auto before = std::chrono::steady_clock::now();
    scene.step();
    samples.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count());
}

std::uint64_t check_cargo(sim::Frontier& scene) {
    const auto& stats = scene.stats();
    std::uint64_t stock = 0;
    for (const auto& [id, depot] : scene.civilians().depots()) {
        if (depot.reserved_out > depot.stock || depot.stock + depot.reserved_in > depot.capacity)
            throw std::logic_error("broken reservation");
        stock += depot.stock;
    }
    if (stock + stats.in_cargo + stats.consumed + scene.civilians().cargo_lost() != stats.mined)
        throw std::logic_error("unbalanced cargo");
    return stock;
}

// Чередуем миры на одном потоке, чтобы замеры не зависели от порядка длинных запусков.
void compare_weather(sim::Frontier& weather, sim::Frontier& calm, std::uint64_t seconds) {
    weather.world().automatic_storms(true);
    calm.world().automatic_storms(false);
    std::vector<double> samples[2];
    sim::Frontier* worlds[]{&weather, &calm};
    for (std::uint64_t time = 0; time < seconds; ++time) {
        for (int pass = 0; pass < 2; ++pass) {
            const auto i = (pass + time) % 2;
            auto& scene = *worlds[i];
            for (travel::Tick tick = 0; tick < travel::ticks_per_second; ++tick)
                measure_step(scene, samples[i]);
            check_cargo(scene);
        }
    }
    for (int i = 0; i < 2; ++i) {
        const auto& stats = worlds[i]->stats();
        std::cout << (i ? "calm" : "weather") << " delivered=" << stats.delivered
                  << " explored=" << stats.explored_systems << " surveyed=" << stats.surveyed
                  << " lost=" << worlds[i]->civilians().cargo_lost() << " ";
        print_profile(samples[i]);
    }
}

} // namespace

int main(int argc, char** argv) {
    const auto seed = argc > 2 ? std::stoull(argv[2]) : 123;
    auto session = scenarios::generated_session(seed);
    auto& scene = *session;
    const auto seconds = argc > 1 ? std::stoull(argv[1]) : 3600ULL;
    if (!seconds) throw std::invalid_argument("expected a positive duration");
    if (argc > 3 && std::string(argv[3]) == "--compare") {
        auto calm = scenarios::generated_session(seed);
        compare_weather(scene, *calm, seconds);
        return 0;
    }
    std::map<std::string, std::size_t> refusals;
    std::uint64_t receipt = 1;
    const bool profile = argc > 3 && (std::string(argv[3]) == "--weather" || std::string(argv[3]) == "--calm");
    if (profile) scene.world().automatic_storms(std::string(argv[3]) == "--weather");
    std::vector<double> samples;
    const bool detail = argc > 3 && std::string(argv[3]) == "--detail";
    std::set<std::uint32_t> visited, inhabited, reachable;
    if (detail) {
        for (const auto& port : scene.outposts()) inhabited.insert(port.system);
        for (const auto origin : inhabited)
            for (const auto id : scene.world().nearby_systems(origin, sim::Frontier::survey_drive.range))
                if (!inhabited.contains(id)) reachable.insert(id);
        std::cout << "reachable from ports in one hop=" << reachable.size() << std::endl;
        auto covered = inhabited;
        auto layer = reachable;
        for (unsigned depth = 1; !layer.empty(); ++depth) {
            covered.insert(layer.begin(), layer.end());
            std::cout << "hops=" << depth << " additional=" << layer.size() << std::endl;
            std::set<std::uint32_t> next;
            for (auto origin : layer)
                for (auto id : scene.world().nearby_systems(origin, sim::Frontier::survey_drive.range))
                    if (!covered.contains(id)) next.insert(id);
            layer.swap(next);
        }
    }
    const auto watched = argc > 4 ? std::stoul(argv[4]) : 0UL;
    const auto start = std::chrono::steady_clock::now();
    for (std::uint64_t elapsed = 0; elapsed < seconds; ++elapsed) {
        const auto second = elapsed + 1;
        for (travel::Tick i = 0; i < travel::ticks_per_second; ++i) {
            if (!profile) {
                scene.step();
                continue;
            }
            measure_step(scene, samples);
        }
        const auto& stats = scene.stats();
        while (const auto* order = scene.civilians().delivery_order(receipt)) {
            if (order->status == sim::DeliveryStatus::Queued) break;
            if (order->status == sim::DeliveryStatus::Denied) ++refusals[order->reason];
            ++receipt;
        }
        const auto stock = check_cargo(scene);
        if (detail) {
            unsigned without = 0, reserve = 0, available = 0, scouts = 0;
            unsigned controllers = 0, idle = 0, maintenance = 0, reposition = 0;
            unsigned dispatched = 0, contracts = 0, shortage = 0;
            for (const auto& ship : scene.world().spacecrafts()) {
                const auto agent = scene.civilians().activity(ship.id);
                const auto free = scene.civilians().can_dispatch(ship.id);
                if (ship.physically_present() && !inhabited.contains(ship.current_system_id))
                    visited.insert(ship.current_system_id);
                if (!agent) ++without;
                else {
                    ++controllers;
                    idle += agent->idle && !agent->maintenance && !ship.warp_drive.active();
                    maintenance += agent->maintenance;
                    if (!agent->idle) {
                        dispatched += agent->source == sim::WorkSource::Dispatcher;
                        contracts += agent->source == sim::WorkSource::Contract;
                        shortage += agent->source == sim::WorkSource::Shortage;
                        reposition += agent->source == sim::WorkSource::Home || agent->source == sim::WorkSource::Parking ||
                            agent->source == sim::WorkSource::Demand;
                    }
                }
                reserve += !agent && free;
                available += free;
                scouts += agent && agent->role == agents::Role::Scout;
                if (ship.id == watched && (second % 60 == 0 || second == seconds)) std::cout << ship.id << " agent=" << bool(agent) << " dispatch=" << free
                    << " system=" << ship.current_system_id << " cargo=" << ship.cargo_lots << std::endl;
            }
            if (second % 60 == 0 || second == seconds)
                std::cout << second << " s, controllers=" << controllers << " without_controller=" << without
                    << " reserve=" << reserve << " idle=" << idle << " maintenance=" << maintenance
                    << " dispatched=" << dispatched << " contracts=" << contracts << " initiative=" << shortage
                    << " reposition=" << reposition
                    << " decisions=" << scene.civilians().stats().detailed + scene.civilians().stats().aggregate
                    << " available=" << available << " scouts=" << scouts << " visited=" << visited.size() << std::endl;
        }
        if (second % 60 == 0 || second == seconds) {
            std::size_t destroyed = 0;
            for (const auto& ship : scene.world().spacecrafts()) destroyed += !ship.alive();
            std::cout << second << " s, mined=" << stats.mined << " stock=" << stock
                      << " consumed=" << stats.consumed << " surveyed=" << stats.surveyed
                      << " explored=" << stats.explored_systems << " mobile=" << stats.mobile_mined << " delivered=" << stats.delivered << " rejected=" << stats.rejected
                      << " docks=" << stats.dock_deliveries << " terminals=" << stats.terminal_deliveries
                      << " active=" << stats.active_orders << " cargo=" << stats.in_cargo
                      << " destroyed=" << destroyed << " lost=" << scene.civilians().cargo_lost() << " elapsed="
                      << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
                      << std::endl;
        }
    }
    if (profile) {
        print_profile(samples);
    }
    if (detail) {
        for (const auto id : reachable)
            if (seconds > 1 && !visited.contains(id)) std::cout << "unvisited in reach=" << id << std::endl;
        std::map<std::string, std::size_t> states;
        for (const auto& ship : scene.world().spacecrafts()) {
            const auto* order = scene.civilians().active_delivery(ship.id);
            if (!order) continue;
            const auto live = scene.civilians().inspection(ship.id);
            const auto activity = scene.civilians().activity(ship.id);
            if (!live || !activity) continue;
            const auto label = std::string(ship.cargo_lots ? "loaded " : "empty ") +
                "step=" + std::to_string(live->action ? int(*live->action) : -1) +
                " search=" + std::to_string(live->last_plan ? int(*live->last_plan) : -1) +
                " refusal=" + std::to_string(int(live->refusal)) +
                " phase=" + std::to_string(int(activity->cargo_phase)) +
                " warp=" + std::to_string(int(ship.warp_drive.execution.state)) + " " + order->reason;
            ++states[label];
        }
        for (const auto& [label, count] : states) std::cout << count << " " << label << std::endl;
    }
    for (const auto& [reason, count] : refusals) std::cout << reason << " x" << count << std::endl;
}
