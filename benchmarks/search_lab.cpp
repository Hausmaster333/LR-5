#include "search/csr_problem.hpp"
#include "search/relaxed_potential.hpp"
#include "search/search_solver.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <random>
#include <unordered_map>
#include <string_view>
#include <vector>

namespace {

using namespace search;
using Clock = std::chrono::steady_clock;
constexpr StateIndex width = 20;
constexpr StateIndex count = width * width;

std::vector<LabArc> make_arcs() {
    std::vector<LabArc> arcs;
    const auto add = [&](StateIndex a, StateIndex b, std::uint64_t cost = 10) {
        arcs.push_back({a, b, static_cast<std::uint32_t>(arcs.size()), cost});
    };
    for (StateIndex i = 0; i < count; ++i) {
        if (i % width + 1 < width) { add(i, i + 1); add(i + 1, i); }
        if (i + width < count) { add(i, i + width); add(i + width, i); }
    }
    add(0, count - 2, 1);
    return arcs;
}

auto potential(const std::vector<LabArc>& arcs, StateIndex goal) {
    std::vector<RelaxedArc> model;
    for (const auto& a : arcs) model.push_back({a.from, a.to, a.cost / 2});
    return relaxed_potential(count, goal, model);
}

void map_demo(const std::vector<LabArc>& arcs, const char* path, bool replay = false) {
    LabGraph graph(count, arcs, LabBackend::Adjacency);
    LabProblem problem{graph, 0, width * (width / 2) + width / 2};
    const auto heuristic = potential(arcs, problem.goal);
    std::vector<SearchEvent<std::uint64_t>> events;
    const SearchObserver<std::uint64_t> observer{&events, [](void* self, const auto& event) {
        static_cast<std::vector<SearchEvent<std::uint64_t>>*>(self)->push_back(event);
    }};
    SearchSolver<std::uint32_t, std::uint64_t> solver;
    const auto result = solver.a_star(problem, [&](StateIndex i) { return heuristic.at(i); }, {}, observer);
    if (!result.is_found()) throw std::runtime_error("map route missing");
    std::ofstream out(path);
    if (!out) throw std::runtime_error("map output");
    if (replay) {
        out << "<!doctype html><meta charset='utf-8'><title>NEXUS search trace</title>"
            << "<style>body{background:#121a27;color:white;font:16px system-ui}button,input{margin:8px}</style>"
            << "<button id='play'>Play / pause</button><input id='step' type='range' min='0'>"
            << "<output id='count'></output><div>";
    }
    out << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 440 475' width='660' height='713'>\n"
        << "<rect width='440' height='475' fill='#121a27'/>\n";
    const auto x = [](StateIndex i) { return i % width * 20 + 28; };
    const auto y = [](StateIndex i) { return i / width * 20 + 32; };
    for (const auto& arc : arcs) {
        if (arc.from >= arc.to) continue;
        out << "<path d='M" << x(arc.from) << ',' << y(arc.from)
            << " L" << x(arc.to) << ',' << y(arc.to) << "' stroke='#52647b'/>\n";
    }
    for (const auto id : result.path) {
        const auto& arc = arcs.at(id);
        out << "<path d='M" << x(arc.from) << ',' << y(arc.from)
            << " L" << x(arc.to) << ',' << y(arc.to) << "' stroke='#f6b94a' stroke-width='3'/>\n";
    }
    out << "<circle cx='" << x(problem.goal) << "' cy='" << y(problem.goal)
        << "' r='8' fill='#f6b94a'><title>Goal</title></circle>\n";
    std::size_t expanded{};
    for (const auto event : events) {
        if (event.kind != SearchEventKind::Expanded) continue;
        ++expanded;
        out << "<circle cx='" << x(event.state) << "' cy='" << y(event.state)
            << "' r='5' fill='#53dceb' data-step='" << expanded << "'><title>Step " << expanded
            << ", state " << event.state << ", g=" << event.cost << "</title></circle>\n";
    }
    out << "<text x='18' y='437' fill='white'>A*: cost " << result.cost
        << ", expanded " << expanded << " (hover for steps)</text></svg>\n";
    if (replay) {
        out << "</div><pre id='log'></pre><script>"
            << "const marks=[...document.querySelectorAll('[data-step]')],"
            << "slider=document.getElementById('step'), counter=document.getElementById('count');"
            << "const events=[";
        for (const auto& event : events) {
            out << '[' << static_cast<int>(event.kind) << ',' << event.state << ',' << event.cost << ',';
            if (event.transition_id) out << "'" << *event.transition_id << "'";
            else out << "null";
            out << "],";
        }
        out << "];slider.max=marks.length; slider.value=0;"
            << "const names=['Discover','Expand','Relax','Push','Pop','Path','Finish'];"
            << "function redraw(){const n=+slider.value;marks.forEach((m,i)=>m.style.visibility=i<n?'visible':'hidden');"
            << "counter.value=n+' / '+marks.length;let count=0;const log=[];"
            << "for(const [kind,state,cost,id] of events){if(kind===1&&++count>n)break;"
            << "log.push(names[kind]+' '+state+' g='+cost+(id!==null?' edge='+id:''));}"
            << "document.getElementById('log').textContent=log.slice(-14).join('\\n');}"
            << "slider.oninput=redraw;let timer;document.getElementById('play').onclick=()=>{"
            << "if(timer){clearInterval(timer);timer=null;return;}if(+slider.value>=marks.length)slider.value=0;"
            << "timer=setInterval(()=>{if(+slider.value>=marks.length){clearInterval(timer);timer=null;return;}"
            << "slider.value=+slider.value+1;redraw();},150);};redraw();</script>";
    }
    if (!out) throw std::runtime_error("map write");
}

void benchmark(const std::vector<LabArc>& arcs) {
    constexpr std::array modes{LabBackend::EdgeList, LabBackend::Adjacency, LabBackend::Csr};
    constexpr std::array names{"edge_list", "adjacency", "csr"};
    constexpr std::array<StateIndex, 4> goals{count - 1, count / 2, count / 3, 15};
    std::array<std::vector<std::uint64_t>, goals.size()> estimates;
    for (std::size_t i = 0; i < goals.size(); ++i) estimates[i] = potential(arcs, goals[i]);
    std::cout << "backend,algorithm,sample,elapsed_ns,build_ns,inspections,expanded,checksum\n";
    std::array<std::uint64_t, goals.size()> expected{};
    for (std::size_t sample = 0; sample <= 7; ++sample) {
        for (std::size_t order = 0; order < modes.size(); ++order) {
            const auto i = (sample + order) % modes.size();
            const auto build_start = Clock::now();
            const LabGraph graph(count, arcs, modes[i]);
            const auto build_elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - build_start).count();
            for (const bool a_star : {sample % 2 != 0, sample % 2 == 0}) {
                std::uint64_t checksum{};
                std::size_t inspections{}, expanded{};
                SearchSolver<std::uint32_t, std::uint64_t> solver;
                const auto query_start = Clock::now();
                for (std::size_t q = 0; q < goals.size(); ++q) {
                    LabProblem problem{graph, 0, goals[q], &inspections};
                    auto result = a_star ? solver.a_star(problem, [&](StateIndex n) { return estimates[q][n]; })
                        : solver.dijkstra(problem);
                    if (!result.is_found()) throw std::runtime_error("benchmark route missing");
                    if (sample == 0 && order == 0 && !a_star) expected[q] = result.cost;
                    if (expected[q] != result.cost) throw std::runtime_error("benchmark cost disagreement");
                    checksum = checksum * 131 + result.cost;
                    expanded += result.metrics.expanded;
                }
                const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - query_start).count();
                if (sample) std::cout << names[i] << ',' << (a_star ? "astar" : "dijkstra")
                    << ',' << sample << ',' << elapsed << ',' << build_elapsed << ',' << inspections
                    << ',' << expanded << ',' << checksum << '\n';
            }
        }
    }
}

void id_benchmark() {
    std::cout << "distribution,lookup,sample,elapsed_ns,checksum\n";
    std::mt19937 random(410);
    for (const std::uint32_t stride : {1U, 16U}) {
        constexpr std::uint32_t n = 4096;
        constexpr auto missing = std::numeric_limits<std::uint32_t>::max();
        std::vector<std::uint32_t> dense(n * stride, missing);
        std::vector<std::pair<std::uint32_t, std::uint32_t>> sorted;
        std::unordered_map<std::uint32_t, std::uint32_t> hash;
        hash.reserve(n);
        for (std::uint32_t i = 0; i < n; ++i) {
            const auto id = i * stride;
            dense[id] = i;
            sorted.emplace_back(id, i);
            hash.emplace(id, i);
        }
        std::vector<std::uint32_t> queries;
        for (std::size_t i = 0; i < 100000; ++i)
            queries.push_back((random() % (n + 50)) * stride + (i % 5 == 0 ? 1 : 0));
        std::uint64_t expected{};
        constexpr std::array names{"dense", "sorted", "unordered_map"};
        for (unsigned sample = 0; sample <= 7; ++sample) {
            for (unsigned offset = 0; offset < names.size(); ++offset) {
                const auto method = (sample + offset) % names.size();
                const auto started = Clock::now();
                std::uint64_t sum{};
                for (auto id : queries) {
                    auto found = missing;
                    if (method == 0) {
                        if (id < dense.size()) found = dense[id];
                    } else if (method == 1) {
                        const auto it = std::ranges::lower_bound(sorted, id, {}, [](const auto& entry) { return entry.first; });
                        if (it != sorted.end() && it->first == id) found = it->second;
                    } else if (const auto it = hash.find(id); it != hash.end()) found = it->second;
                    sum = sum * 131 + found;
                }
                const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - started).count();
                if (sample == 0 && offset == 0) expected = sum;
                if (sum != expected) throw std::runtime_error("ID lookup disagreement");
                if (sample) std::cout << stride << ',' << names[method] << ',' << sample << ',' << elapsed << ',' << sum << '\n';
            }
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    const auto arcs = make_arcs();
    if (argc == 2 && std::string_view(argv[1]) == "--ids") { id_benchmark(); return 0; }
    if (argc == 3 && (std::string_view(argv[1]) == "--map" || std::string_view(argv[1]) == "--replay")) {
        map_demo(arcs, argv[2], std::string_view(argv[1]) == "--replay");
        return 0;
    }
    if (argc != 1) return 1;
    benchmark(arcs);
}
