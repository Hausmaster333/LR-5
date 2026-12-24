#include <scenarios/generated_session.hpp>
#include "app/application.hpp"

#include <iostream>
#include <charconv>
#include <string_view>
#include <stdexcept>

// Запускает приложение и обрабатывает ошибки
int main(int argument_count, char* arguments[]) {
    try {
        const std::filesystem::path executable_path = argument_count > 0
            ? arguments[0]
            : "space_sim";
        const std::string_view mode = argument_count > 1 ? arguments[1] : "--nexus";
        if (mode == "--nexus" && argument_count <= 3) {
            std::uint64_t seed = 123;
            if (argument_count == 3) {
                const std::string_view input = arguments[2];
                const auto end = input.data() + input.size();
                const auto parsed = std::from_chars(input.data(), end, seed);
                if (parsed.ec != std::errc{} || parsed.ptr != end) throw std::invalid_argument("invalid seed");
            }
            Application nexus(executable_path, {}, scenarios::generated_session(seed));
            return nexus.run();
        }
        if (argument_count == 3 && mode == "--world-demo")
            return Application(executable_path, app::lr5_presentation()).run_world_demo(arguments[2]);
        if (argument_count == 2) {
            const auto demo = [&] { return Application(executable_path, app::lr5_presentation()); };
            if (mode == "--strategy-session") return demo().run_strategy_session();
            if (mode == "--strategy-demo") return demo().run_strategy_demo();
            if (mode == "--agents-session") return demo().run(true);
            if (mode == "--agents-session-smoke") return demo().run(true, true);
            if (mode == "--factions-demo") return demo().run_factions_demo();
            if (mode == "--scale-world-demo") return demo().run_populated_scale_demo();
            if (mode == "--scale-demo-pan") return demo().run_agents_demo(true, true);
            if (mode == "--scale-demo") return demo().run_agents_demo(true);
            if (mode == "--agents-demo") return demo().run_agents_demo();
            if (mode == "--travel-demo") return demo().run_travel_demo();
            if (mode == "--lr5") return demo().run();
        }
        throw std::invalid_argument("unknown mode or argument count; use --nexus [seed] or --lr5");
    } catch (const std::exception& error) {
        std::cerr << "Fatal error: " << error.what() << '\n';
        return 1;
    }
}
