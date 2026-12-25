add_library(sim_core STATIC
    src/sim/models/prototype_catalog.cpp
    src/sim/models/assembly.cpp
    src/sim/agents/agent_simulation.cpp
    src/sim/agents/avoidance.cpp
    src/sim/agents/dispatch.cpp
    src/sim/agents/execution.cpp
    src/sim/agents/cargo_transfer.cpp
    src/sim/agents/observation.cpp
    src/sim/agents/mission_state.cpp
    src/sim/agents/planning.cpp
    src/sim/agents/world_agent_store.cpp
    src/sim/factions.cpp
    src/sim/flight/coasting.cpp
    src/sim/flight/docking.cpp
    src/sim/models/construction.cpp
    src/sim/flight/flight_objects.cpp
    src/sim/flight/spacecraft.cpp
    src/sim/flight/spacecraft_mass.cpp
    src/sim/flight/station.cpp
    src/sim/flight/targeting.cpp
    src/sim/flight/weapons.cpp
    src/sim/navigation/hierarchical_navigation.cpp
    src/sim/navigation/hierarchical_preview.cpp
    src/sim/navigation/hybrid_routes.cpp
    src/sim/navigation/navigation_network.cpp
    src/sim/navigation/route_planner.cpp
    src/sim/navigation/warp.cpp
    src/sim/navigation/warp_storm.cpp
    src/sim/physics/collision_geometry.cpp
    src/sim/physics/collisions.cpp
    src/sim/physics/gravity.cpp
    src/sim/physics/rigid_body.cpp
    src/sim/simulation.cpp
    src/sim/world/asteroid_motion.cpp
    src/sim/world/celestial_objects.cpp
    src/sim/world/dynamic_objects.cpp
    src/sim/world/world_registry.cpp
    src/sim/world/initial_scene.cpp
    src/sim/world/orbital_motion.cpp
    src/sim/world/region_install.cpp
    src/sim/world/universe.cpp
    src/sim/world/universe_builder.cpp
    src/sim/world/frontier.cpp
    src/sim/world/autonomy.cpp
    src/sim/world/station_planning.cpp
    src/sim/world/world_loader.cpp
)
target_include_directories(sim_core PUBLIC include)
find_package(Threads REQUIRED)
target_link_libraries(sim_core PUBLIC search_core PRIVATE Threads::Threads)
nexus_warnings(sim_core)

add_library(nexus_content STATIC src/scenarios/generated_session.cpp src/scenarios/frontier_models.cpp)
target_link_libraries(nexus_content PUBLIC sim_core)
nexus_warnings(nexus_content)

if(BUILD_TESTING OR SIMULATION_BUILD_BENCHMARKS)
    add_library(nexus_test_worlds STATIC
        tests/support/test_world.cpp
        tests/support/scaling.cpp
        tests/support/strategy.cpp
    )
    target_include_directories(nexus_test_worlds PUBLIC tests)
    target_link_libraries(nexus_test_worlds PUBLIC sim_core)
    nexus_warnings(nexus_test_worlds)
endif()
