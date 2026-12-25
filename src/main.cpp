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
            auto session = scenarios::generated_session(seed);
            Application nexus(executable_path, *session);
            return nexus.run();
        }
        throw std::invalid_argument("usage: space_sim [--nexus [seed]]");
    } catch (const std::exception& error) {
        std::cerr << "Fatal error: " << error.what() << '\n';
        return 1;
    }
}
