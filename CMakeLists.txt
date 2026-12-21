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

    add_test(NAME snake_case_negative_fixtures COMMAND ${CMAKE_COMMAND}
        -DPROJECT_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
        -DFIXTURE_ROOT=${CMAKE_CURRENT_BINARY_DIR}/naming_fixture
        -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_naming_fixtures.cmake)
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

option(NEXUS_BUILD_SCENARIOS "Build the LR-5 scenario pack and its consumers" ON)
if(BUILD_SIMULATOR_UI AND NOT NEXUS_BUILD_SCENARIOS)
    message(FATAL_ERROR "The desktop application requires NEXUS_BUILD_SCENARIOS")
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

add_library(sim_core STATIC)
target_sources(sim_core PRIVATE
    src/sim/navigation/route_graph.cpp
    src/sim/navigation/route_planner.cpp
    src/sim/simulation.cpp
    src/sim/physics/collisions.cpp
    src/sim/physics/collision_geometry.cpp
    src/sim/flight/docking.cpp
    src/sim/physics/gravity.cpp
    src/sim/world/asteroid_motion.cpp
    src/sim/flight/spacecraft_mass.cpp
    src/sim/physics/rigid_body.cpp
    src/sim/world/initial_scene.cpp
    src/sim/flight/spacecraft.cpp
    src/sim/flight/station.cpp
    src/sim/flight/weapons.cpp
    src/sim/navigation/warp.cpp
    src/sim/agents/agent_simulation.cpp
    src/sim/agents/observation.cpp
    src/sim/agents/planning.cpp
    src/sim/agents/execution.cpp
    src/sim/agents/dispatch.cpp
    src/sim/world/universe.cpp
    src/sim/world/world_loader.cpp
    src/sim/flight/coasting.cpp
    src/sim/navigation/hierarchical_navigation.cpp
    src/sim/navigation/hierarchical_preview.cpp
    src/sim/world/region_install.cpp
    src/sim/navigation/hybrid_routes.cpp
    src/sim/factions.cpp
    src/sim/world/orbital_motion.cpp
)
target_include_directories(sim_core PUBLIC include)
target_link_libraries(sim_core PUBLIC search_core)

if(NEXUS_BUILD_SCENARIOS)
    add_library(nexus_scenarios STATIC)
    target_sources(nexus_scenarios PRIVATE src/scenarios/lr5.cpp
        src/scenarios/scaling.cpp src/scenarios/strategy.cpp)
    target_link_libraries(nexus_scenarios PUBLIC sim_core)
    if(MSVC)
        target_compile_options(nexus_scenarios PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(nexus_scenarios PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

function(add_nexus_scenario_test target)
    if(NEXUS_BUILD_SCENARIOS)
        add_library_test(${target} nexus_scenarios)
    endif()
endfunction()


if(MSVC)
    # /utf-8: исходники в UTF-8 без BOM, в строках есть русский текст —
    # без этого флага MSVC воспринимает исходники как CP1251 и ломает строки (mojibake).
    target_compile_options(sim_core PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(sim_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(SIMULATION_BUILD_BENCHMARKS)
    if(NEXUS_BUILD_SCENARIOS)
        add_executable(populated_world_benchmark benchmarks/populated_world_benchmark.cpp)
        target_link_libraries(populated_world_benchmark PRIVATE nexus_scenarios)
    endif()
    add_executable(hierarchical_navigation_benchmark benchmarks/hierarchical_navigation_benchmark.cpp)
    target_link_libraries(hierarchical_navigation_benchmark PRIVATE sim_core)
    if(NEXUS_BUILD_SCENARIOS)
        add_executable(navigation_adapter_benchmark benchmarks/navigation_adapter_benchmark.cpp)
        target_link_libraries(navigation_adapter_benchmark PRIVATE nexus_scenarios)
    endif()
    if(NEXUS_BUILD_SCENARIOS)
        add_executable(mixed_world_benchmark benchmarks/mixed_world_benchmark.cpp)
        target_link_libraries(mixed_world_benchmark PRIVATE nexus_scenarios)
    endif()
endif()

if(BUILD_SIMULATOR_UI)
    add_library(space_sim_frontend STATIC)
    target_sources(space_sim_frontend PRIVATE
        src/app/application.cpp
        src/app/presentation_profile.cpp
        src/app/camera.cpp
        src/app/demos/travel.cpp
        src/app/demos/factions.cpp
        src/app/demos/world.cpp
        src/app/demos/agents.cpp
        src/app/input.cpp
        src/app/map/render.cpp
        src/app/render/scene.cpp
        src/app/render/assets.cpp
        src/app/render/effects.cpp
        src/app/ui/hud.cpp
        src/app/ui/navigation.cpp
        src/app/ui/pilot.cpp
        src/app/ui/observer.cpp
        src/app/ui/strategy_orders.cpp
        src/app/ui/format.cpp
        src/app/strategy.cpp
    )
    target_link_libraries(space_sim_frontend PUBLIC nexus_scenarios sfml-graphics sfml-window sfml-system)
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
    if(NEXUS_BUILD_SCENARIOS)
        add_executable(sim_tests tests/physics_tests.cpp)
        target_link_libraries(sim_tests PRIVATE nexus_scenarios)
        if(MSVC)
            target_compile_options(sim_tests PRIVATE /W4 /permissive- /utf-8)
        else()
            target_compile_options(sim_tests PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        add_test(NAME physics_tests COMMAND sim_tests)
    endif()
    add_nexus_scenario_test(travel_sim_tests)
    add_nexus_scenario_test(route_diagnostics_tests)
    add_nexus_scenario_test(simulation_clock_tests)
    add_nexus_scenario_test(scaling_sim_tests)
    add_nexus_scenario_test(scaling_world_tests)
    add_library_test(hierarchical_navigation_tests sim_core)
    add_nexus_scenario_test(navigation_index_tests)
    add_nexus_scenario_test(strategy_logistics_tests)
    add_nexus_scenario_test(order_lifecycle_tests)
    add_nexus_scenario_test(agent_route_contract_tests)
    add_nexus_scenario_test(strategy_assignment_failure_tests)
    add_nexus_scenario_test(agent_session_reset_tests)
    add_nexus_scenario_test(agent_scene_knowledge_tests)
    add_nexus_scenario_test(overlapping_depot_tests)
    add_nexus_scenario_test(retired_order_service_tests)
    add_nexus_scenario_test(agents_sim_tests)
    add_nexus_scenario_test(agent_work_contract_tests)
    add_nexus_scenario_test(worldgen_sim_tests)
    add_nexus_scenario_test(region_contract_tests)
    add_library_test(world_definition_tests sim_core)
    add_library_test(docking_boundaries_tests sim_core)
    add_library_test(view_model_tests sim_core)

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
