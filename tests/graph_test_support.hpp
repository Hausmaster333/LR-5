#pragma once

#include <exception>
#include <iostream>
#include <source_location>
#include <utility>

namespace graph_tests {

struct TestFailure {
    const char* message;
    std::source_location location;
};

inline void expect(bool condition, const char* message,
    std::source_location location = std::source_location::current()) {
    if (!condition) {
        throw TestFailure{message, location};
    }
}

template <class Error, class Action>
void expect_throws(Action&& action, const char* message,
    std::source_location location = std::source_location::current()) {
    try {
        std::forward<Action>(action)();
    } catch (const Error&) {
        return;
    }
    throw TestFailure{message, location};
}

template <class Tests>
int run(Tests tests) {
    try {
        tests();
        return 0;
    } catch (const TestFailure& failure) {
        std::cerr << failure.location.file_name() << ':' << failure.location.line()
                  << ' ' << failure.message << '\n';
    } catch (const std::exception& error) {
        std::cerr << "Unexpected exception: " << error.what() << '\n';
    }
    return 1;
}

} // namespace graph_tests
