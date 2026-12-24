if(NOT NEXUS_BUILD_SCENARIOS)
    message(FATAL_ERROR "The desktop application requires NEXUS_BUILD_SCENARIOS")
endif()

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
    src/app/ui/session.cpp
    src/app/ui/observer.cpp
    src/app/ui/strategy_orders.cpp
    src/app/ui/format.cpp
    src/app/strategy.cpp
)
target_link_libraries(space_sim_frontend PUBLIC nexus_scenarios sfml-graphics sfml-window sfml-system)
add_executable(space_sim src/main.cpp)
target_link_libraries(space_sim PRIVATE space_sim_frontend)
nexus_warnings(space_sim_frontend)
nexus_warnings(space_sim)

if(MINGW)
    target_link_options(space_sim PRIVATE -static -static-libgcc -static-libstdc++)
endif()

# Приложение ищет ресурсы рядом с исполняемым файлом.
add_custom_command(TARGET space_sim POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_directory "${PROJECT_SOURCE_DIR}/assets"
        "$<TARGET_FILE_DIR:space_sim>/assets"
    VERBATIM)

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
