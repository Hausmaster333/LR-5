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

add_library(space_sim_frontend STATIC
    src/app/application.cpp
    src/app/camera.cpp
    src/app/input.cpp
    src/app/map/render.cpp
    src/app/render/scene.cpp
    src/app/render/orbita.cpp
    src/app/render/assets.cpp
    src/app/render/effects.cpp
    src/app/render/warp_space.cpp
    src/app/map/storms.cpp
    src/app/ui/hud.cpp
    src/app/ui/navigation.cpp
    src/app/ui/pilot.cpp
    src/app/ui/session.cpp
    src/app/ui/observer_panels.cpp
    src/app/ui/agent_roster.cpp
    src/app/ui/observer.cpp
    src/app/ui/strategy_orders.cpp
    src/app/ui/format.cpp
)
target_link_libraries(space_sim_frontend PUBLIC nexus_content sfml-graphics sfml-window sfml-system)
add_executable(space_sim src/main.cpp)
target_link_libraries(space_sim PRIVATE space_sim_frontend)
nexus_warnings(space_sim_frontend)
nexus_warnings(space_sim)

if(MINGW)
    target_link_options(space_sim PRIVATE -static -static-libgcc -static-libstdc++)
endif()

# Приложение ищет ресурсы рядом с исполняемым файлом.
set(runtime_assets ship.png station.png standard_missile.png homing_missile.png
    stellar_gate.png galactic_gate.png local_beacon.png stellar_beacon.png
    ore.png ice.png mining_complex.png cargo_terminal.png research_station.png fuel_station.png
    GolosText.ttf GolosText-OFL.txt)
list(TRANSFORM runtime_assets PREPEND "${PROJECT_SOURCE_DIR}/assets/")
set_property(TARGET space_sim APPEND PROPERTY LINK_DEPENDS "${runtime_assets}")
add_custom_command(TARGET space_sim POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E make_directory "$<TARGET_FILE_DIR:space_sim>/assets"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different ${runtime_assets} "$<TARGET_FILE_DIR:space_sim>/assets"
    VERBATIM)

install(TARGETS space_sim RUNTIME DESTINATION . COMPONENT Runtime)
install(FILES README.md DESTINATION . COMPONENT Runtime)
if(NOT NEXUS_USE_SYSTEM_SFML)
    install(FILES ${sfml_SOURCE_DIR}/license.md DESTINATION .
            RENAME SFML_LICENSE.md COMPONENT Runtime)
endif()
install(FILES ${runtime_assets} DESTINATION assets COMPONENT Runtime)

# Фикстуры не могут попасть в клиент даже косвенно через цели контента.
foreach(target sim_core nexus_content space_sim_frontend space_sim)
    get_target_property(links ${target} LINK_LIBRARIES)
    if("nexus_test_worlds" IN_LIST links)
        message(FATAL_ERROR "${target} cannot depend on test worlds")
    endif()
endforeach()
