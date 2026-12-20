cmake_minimum_required(VERSION 3.20)
project(SaturnFlightSimulation VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Для одноконфигурационных генераторов (Makefiles, Ninja) по умолчанию
# собираем Release, если тип сборки явно не задан.
get_property(_multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(NOT _multi_config AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Тип сборки по умолчанию" FORCE)
endif()

option(BUILD_SIMULATOR "Build LR-5 simulation and physics tests" ON)
option(BUILD_SIMULATOR_UI "Build the SFML front end when simulation is enabled" ON)
option(ECS_BUILD_BENCHMARKS "Build the standalone ECS benchmark" OFF)
option(SEARCH_BUILD_BENCHMARKS "Build the standalone routing benchmark" OFF)
option(SIMULATION_BUILD_BENCHMARKS "Build the event-scale benchmark" OFF)
include(CTest)

if(SIMULATION_BUILD_BENCHMARKS)
    add_executable(simulation_scale_benchmark benchmarks/simulation_scale_benchmark.cpp)
    target_include_directories(simulation_scale_benchmark PRIVATE include)
    target_compile_features(simulation_scale_benchmark PRIVATE cxx_std_20)
endif()

add_library(ecs_core INTERFACE)
target_include_directories(ecs_core INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(ecs_core INTERFACE cxx_std_20)

add_library(dense_storage INTERFACE)
target_include_directories(dense_storage INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(dense_storage INTERFACE cxx_std_20)

add_library(graph_core INTERFACE)
target_link_libraries(graph_core INTERFACE dense_storage)

add_library(binary_heap INTERFACE)
target_include_directories(binary_heap INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(binary_heap INTERFACE cxx_std_20)

add_library(search_core INTERFACE)
target_link_libraries(search_core INTERFACE graph_core binary_heap)
target_compile_features(search_core INTERFACE cxx_std_20)

function(add_ecs_program target source)
    add_executable(${target} ${source})
    target_link_libraries(${target} PRIVATE ecs_core)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

function(add_library_test target library)
    add_executable(${target} tests/${target}.cpp)
    target_link_libraries(${target} PRIVATE ${library})
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

if(BUILD_TESTING)
    add_ecs_program(ecs_tests tests/ecs_tests.cpp)
    add_ecs_program(ecs_model_tests tests/ecs_model_tests.cpp)
    add_test(NAME ecs_tests COMMAND ecs_tests)
    add_test(NAME ecs_model_tests COMMAND ecs_model_tests)
    add_library_test(dense_storage_tests dense_storage)
    add_library_test(graph_tests graph_core)
    add_library_test(graph_model_tests graph_core)
    add_library_test(graph_failure_tests graph_core)
    add_library_test(binary_heap_tests binary_heap)
    add_library_test(search_tests search_core)
    add_library_test(search_solver_tests search_core)
    add_library_test(search_cost_tests search_core)
    add_library_test(search_model_tests search_core)
    add_library_test(search_traversal_tests search_core)
    add_library_test(search_yen_tests search_core)
    add_library_test(search_lab_tests search_core)
    add_library_test(worldgen_tests search_core)
    add_library_test(travel_core_tests search_core)
    add_library_test(agents_core_tests search_core)
    add_library_test(civilian_approach_tests search_core)
    add_library_test(simulation_scheduler_tests search_core)
    add_library_test(factions_core_tests search_core)
    add_library_test(search_algorithms_header_tests search_core)

    # Каждый публичный заголовок проверяем в отдельной единице трансляции.
    add_library(search_headers OBJECT)
    target_link_libraries(search_headers PRIVATE search_core)
    foreach(header IN ITEMS containers/binary_heap search/types search/concepts
            search/graph_search search/graph_traversal search/search_solver search/algorithms search/search
            factions/model factions/influence)
        set(source "${CMAKE_CURRENT_BINARY_DIR}/headers/${header}.cpp")
        file(GENERATE OUTPUT "${source}" CONTENT "#include <${header}.hpp>\n")
        target_sources(search_headers PRIVATE "${source}")
    endforeach()

    add_test(NAME snake_case_identifiers COMMAND ${CMAKE_COMMAND}
        "-DPROJECT_ROOT=${CMAKE_CURRENT_SOURCE_DIR}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/CheckNaming.cmake")
endif()

if(ECS_BUILD_BENCHMARKS)
    add_ecs_program(ecs_benchmark benchmarks/ecs_benchmark.cpp)
endif()

if(SEARCH_BUILD_BENCHMARKS)
    add_executable(search_lab benchmarks/search_lab.cpp)
    target_link_libraries(search_lab PRIVATE search_core)
    add_executable(world_lab benchmarks/world_lab.cpp)
    target_link_libraries(world_lab PRIVATE search_core)
    add_executable(search_route_benchmark benchmarks/search_route_benchmark.cpp)
    target_link_libraries(search_route_benchmark PRIVATE search_core)
    if(MSVC)
        target_compile_options(search_route_benchmark PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(search_route_benchmark PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

if(NOT BUILD_SIMULATOR)
    return()
endif()

option(NEXUS_USE_SYSTEM_SFML "Use an installed SFML 2.6.2 package" OFF)
option(NEXUS_ENABLE_GRAPHICS_TESTS "Build native display-dependent tests" OFF)
if(BUILD_SIMULATOR_UI)
    if(NEXUS_USE_SYSTEM_SFML)
        find_package(SFML 2.6.2 EXACT CONFIG REQUIRED COMPONENTS graphics window system)
    else()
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
    endif()
endif()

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
    src/agent_simulation.cpp
    src/agent_observation.cpp
    src/agent_planning.cpp
    src/agent_execution.cpp
    src/agent_strategy.cpp
    src/SimulationWorld.cpp
    src/simulation_coast.cpp
    src/hierarchical_navigation.cpp
    src/simulation_strategy.cpp
    src/simulation_generation.cpp
    src/simulation_factions.cpp
    src/World.cpp
)
target_include_directories(sim_core PUBLIC include)
target_link_libraries(sim_core PUBLIC search_core)

if(MSVC)
    # /utf-8: исходники в UTF-8 без BOM, в строках есть русский текст —
    # без этого флага MSVC воспринимает исходники как CP1251 и ломает строки (mojibake).
    target_compile_options(sim_core PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(sim_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(SIMULATION_BUILD_BENCHMARKS)
    add_executable(populated_world_benchmark benchmarks/populated_world_benchmark.cpp)
    target_link_libraries(populated_world_benchmark PRIVATE sim_core)
    add_executable(hierarchical_navigation_benchmark benchmarks/hierarchical_navigation_benchmark.cpp)
    target_link_libraries(hierarchical_navigation_benchmark PRIVATE sim_core)
    add_executable(navigation_adapter_benchmark benchmarks/navigation_adapter_benchmark.cpp)
    target_link_libraries(navigation_adapter_benchmark PRIVATE sim_core)
    add_executable(mixed_world_benchmark benchmarks/mixed_world_benchmark.cpp)
    target_link_libraries(mixed_world_benchmark PRIVATE sim_core)
endif()

if(BUILD_SIMULATOR_UI)
    add_library(space_sim_frontend STATIC
        src/Application.cpp
        src/ApplicationCamera.cpp
        src/application_world_demo.cpp
        src/application_agents_demo.cpp
        src/ApplicationInput.cpp
        src/ApplicationMap.cpp
        src/ApplicationRendering.cpp
        src/ApplicationUi.cpp
        src/application_navigation_ui.cpp
        src/application_pilot_ui.cpp
        src/application_observer_ui.cpp
        src/application_strategy.cpp
    )
    target_link_libraries(space_sim_frontend PUBLIC sim_core sfml-graphics sfml-window sfml-system)
    add_executable(space_sim src/main.cpp)
    target_link_libraries(space_sim PRIVATE space_sim_frontend)
    if(BUILD_TESTING AND NEXUS_ENABLE_GRAPHICS_TESTS)
        add_executable(transit_ui_tests tests/transit_ui_tests.cpp)
        target_link_libraries(transit_ui_tests PRIVATE space_sim_frontend)
        add_test(NAME transit_ui_tests COMMAND transit_ui_tests "$<TARGET_FILE:space_sim>")
        set_tests_properties(transit_ui_tests PROPERTIES LABELS graphics)
        if(MSVC)
            target_compile_options(transit_ui_tests PRIVATE /W4 /permissive- /utf-8)
        endif()
        add_custom_command(TARGET transit_ui_tests POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/assets"
                "$<TARGET_FILE_DIR:space_sim>/assets")
    endif()

    if(MSVC)
        target_compile_options(space_sim_frontend PRIVATE /W4 /permissive- /utf-8)
        target_compile_options(space_sim PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(space_sim_frontend PRIVATE -Wall -Wextra -Wpedantic)
        target_compile_options(space_sim PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    if(MINGW)
        target_link_options(space_sim PRIVATE -static -static-libgcc -static-libstdc++)
    endif()
endif()

if(BUILD_TESTING)
    add_executable(sim_tests tests/PhysicsTests.cpp)
    target_link_libraries(sim_tests PRIVATE sim_core)
    if(MSVC)
        target_compile_options(sim_tests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(sim_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME physics_tests COMMAND sim_tests)
    add_library_test(travel_sim_tests sim_core)
    add_library_test(route_diagnostics_tests sim_core)
    add_library_test(simulation_clock_tests sim_core)
    add_library_test(scaling_sim_tests sim_core)
    add_library_test(scaling_world_tests sim_core)
    add_library_test(hierarchical_navigation_tests sim_core)
    add_library_test(navigation_index_tests sim_core)
    add_library_test(strategy_logistics_tests sim_core)
    add_library_test(order_lifecycle_tests sim_core)
    add_library_test(agent_route_contract_tests sim_core)
    add_library_test(strategy_assignment_failure_tests sim_core)
    add_library_test(agent_session_reset_tests sim_core)
    add_library_test(agent_scene_knowledge_tests sim_core)
    add_library_test(overlapping_depot_tests sim_core)
    add_library_test(retired_order_service_tests sim_core)
    add_library_test(agents_sim_tests sim_core)
    add_library_test(agent_work_contract_tests sim_core)
    add_library_test(worldgen_sim_tests sim_core)

    add_ecs_program(ecs_orbit_tests tests/ecs_orbit_tests.cpp)
    target_link_libraries(ecs_orbit_tests PRIVATE sim_core)
    add_test(NAME ecs_orbit_tests COMMAND ecs_orbit_tests)
endif()

if(BUILD_SIMULATOR_UI)
    install(TARGETS space_sim RUNTIME DESTINATION . COMPONENT Runtime)
    install(FILES README.md DESTINATION . COMPONENT Runtime)
    install(FILES data/m4_catalog.csv DESTINATION data COMPONENT Runtime)
    if(NOT NEXUS_USE_SYSTEM_SFML)
        install(FILES ${sfml_SOURCE_DIR}/license.md DESTINATION .
                RENAME SFML_LICENSE.md COMPONENT Runtime)
    endif()
    install(DIRECTORY assets DESTINATION . COMPONENT Runtime
            FILES_MATCHING
            PATTERN "*.png"
            PATTERN "GolosText.ttf"
            PATTERN "GolosText-OFL.txt"
            PATTERN "*_source.png" EXCLUDE)
endif()
