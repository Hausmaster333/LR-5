cmake_minimum_required(VERSION 3.20)
project(SaturnFlightSimulation VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)

set(BUILD_SHARED_LIBS OFF CACHE BOOL "Build static libraries" FORCE)
set(SFML_BUILD_AUDIO OFF CACHE BOOL "" FORCE)
set(SFML_BUILD_NETWORK OFF CACHE BOOL "" FORCE)
set(SFML_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(SFML_BUILD_DOC OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    SFML
    GIT_REPOSITORY https://github.com/SFML/SFML.git
    GIT_TAG 2.6.2
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(SFML)

add_library(sim_core STATIC
    src/Navigation.cpp
    src/Simulation.cpp
    src/SimulationCollisions.cpp
    src/SimulationDocking.cpp
    src/SimulationPhysics.cpp
    src/SimulationScene.cpp
    src/SimulationSpacecraft.cpp
    src/SimulationStation.cpp
    src/SimulationWeapons.cpp
    src/SimulationWarp.cpp
    src/SimulationWorld.cpp
    src/World.cpp
)
target_include_directories(sim_core PUBLIC include)

if(MSVC)
    target_compile_options(sim_core PRIVATE /W4 /permissive-)
else()
    target_compile_options(sim_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(space_sim src/Application.cpp)
target_link_libraries(space_sim PRIVATE sim_core sfml-graphics sfml-window sfml-system)

if(MSVC)
    target_compile_options(space_sim PRIVATE /W4 /permissive-)
else()
    target_compile_options(space_sim PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(MINGW)
    target_link_options(space_sim PRIVATE -static -static-libgcc -static-libstdc++)
endif()

enable_testing()
add_executable(sim_tests tests/PhysicsTests.cpp)
target_link_libraries(sim_tests PRIVATE sim_core)
if(MSVC)
    target_compile_options(sim_tests PRIVATE /W4 /permissive-)
else()
    target_compile_options(sim_tests PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME physics_tests COMMAND sim_tests)
add_test(
    NAME snake_case_identifiers
    COMMAND ${CMAKE_COMMAND}
        -DPROJECT_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/CheckNaming.cmake
)

install(TARGETS space_sim RUNTIME DESTINATION . COMPONENT Runtime)
install(FILES README.md DESTINATION . COMPONENT Runtime)
install(FILES ${sfml_SOURCE_DIR}/license.md DESTINATION .
        RENAME SFML_LICENSE.md COMPONENT Runtime)
install(DIRECTORY assets DESTINATION . COMPONENT Runtime
        FILES_MATCHING
        PATTERN "*.png"
        PATTERN "*_source.png" EXCLUDE)
