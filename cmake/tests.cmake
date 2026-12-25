function(nexus_tests library)
    foreach(target IN LISTS ARGN)
        add_executable(${target} tests/${target}.cpp)
        target_link_libraries(${target} PRIVATE ${library})
        nexus_warnings(${target})
        add_test(NAME ${target} COMMAND ${target})
    endforeach()
endfunction()

nexus_tests(ecs_core ecs_tests ecs_model_tests)
nexus_tests(dense_storage dense_storage_tests)
nexus_tests(graph_core graph_tests graph_model_tests graph_failure_tests)
nexus_tests(binary_heap binary_heap_tests)
nexus_tests(search_core
    search_tests search_solver_tests search_cost_tests search_model_tests
    search_traversal_tests search_yen_tests search_lab_tests search_algorithms_header_tests
    worldgen_tests travel_core_tests agents_core_tests civilian_approach_tests
    simulation_scheduler_tests factions_core_tests
)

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

if(TARGET sim_core)
    add_test(NAME simulation_boundaries COMMAND ${CMAKE_COMMAND}
        "-DPROJECT_ROOT=${CMAKE_CURRENT_SOURCE_DIR}" -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_boundaries.cmake")
    nexus_tests(nexus_content frontier_tests generated_session_tests warp_storm_tests crew_tests)
    nexus_tests(sim_core avoidance_tests hull_contact_tests universe_builder_tests prototype_catalog_tests hierarchical_navigation_tests world_definition_tests
        railgun_allocation_tests docking_boundaries_tests world_ecs_tests view_model_tests ecs_orbit_tests)
    target_link_libraries(ecs_orbit_tests PRIVATE ecs_core)
endif()

if(TARGET nexus_test_worlds)
    add_executable(sim_tests tests/physics_tests.cpp)
    target_link_libraries(sim_tests PRIVATE nexus_test_worlds)
    nexus_warnings(sim_tests)
    foreach(group orbit stability docking weapons impact systems travel)
        add_test(NAME physics_${group} COMMAND sim_tests ${group})
    endforeach()
    set_tests_properties(physics_stability PROPERTIES LABELS long)

    nexus_tests(nexus_test_worlds
        travel_sim_tests route_diagnostics_tests simulation_clock_tests
        scaling_sim_tests scaling_world_tests navigation_index_tests
        strategy_logistics_tests order_lifecycle_tests agent_route_contract_tests
        strategy_assignment_failure_tests agent_session_reset_tests agent_scene_knowledge_tests
        overlapping_depot_tests retired_order_service_tests agents_sim_tests
        agent_work_contract_tests worldgen_sim_tests region_contract_tests
    )
endif()

if(TARGET space_sim AND NEXUS_ENABLE_GRAPHICS_TESTS)
    add_executable(transit_ui_tests tests/transit_ui_tests.cpp)
    target_link_libraries(transit_ui_tests PRIVATE space_sim_frontend)
    nexus_warnings(transit_ui_tests)
    add_dependencies(transit_ui_tests space_sim)
    add_test(NAME transit_ui_tests COMMAND transit_ui_tests "$<TARGET_FILE:space_sim>")
    set_tests_properties(transit_ui_tests PROPERTIES LABELS graphics)
endif()
