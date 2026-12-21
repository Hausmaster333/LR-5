#include "app/application.hpp"

#include <iostream>

// Запускает приложение и обрабатывает ошибки
int main(int argument_count, char* arguments[]) {
    try {
        const std::filesystem::path executable_path = argument_count > 0
            ? arguments[0]
            : "space_sim";
        Application application(executable_path, app::lr5_presentation());
        if (argument_count == 2 && std::string(arguments[1]) == "--strategy-session")
            return application.run_strategy_session();
        if (argument_count == 2 && std::string(arguments[1]) == "--strategy-demo")
            return application.run_strategy_demo();
        if (argument_count == 2 && std::string(arguments[1]) == "--agents-session")
            return application.run(true);
        if (argument_count == 2 && std::string(arguments[1]) == "--agents-session-smoke")
            return application.run(true, true);
        if (argument_count == 2 && std::string(arguments[1]) == "--factions-demo")
            return application.run_factions_demo();
        if (argument_count == 2 && std::string(arguments[1]) == "--scale-world-demo")
            return application.run_populated_scale_demo();
        if (argument_count == 2 && std::string(arguments[1]) == "--scale-demo-pan")
            return application.run_agents_demo(true, true);
        if (argument_count == 2 && std::string(arguments[1]) == "--scale-demo")
            return application.run_agents_demo(true);
        if (argument_count == 2 && std::string(arguments[1]) == "--agents-demo")
            return application.run_agents_demo();
        if (argument_count == 3 && std::string(arguments[1]) == "--world-demo")
            return application.run_world_demo(arguments[2]);
        return argument_count == 2 && std::string(arguments[1]) == "--travel-demo"
            ? application.run_travel_demo() : application.run();
    } catch (const std::exception& error) {
        std::cerr << "Fatal error: " << error.what() << '\n';
        return 1;
    }
}
