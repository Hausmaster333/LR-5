cmake_minimum_required(VERSION 3.20)

set(action "${CMAKE_ARGV3}")
if(CMAKE_ARGC EQUAL 3)
    set(action release)
elseif(NOT CMAKE_ARGC EQUAL 4 OR NOT action MATCHES "^(release|debug|test|quick|libs|headless|neutral|bench|install)$")
    message(FATAL_ERROR "Usage: cmake -P build.cmake [release|debug|test|quick|libs|headless|neutral|bench|install]")
endif()

if(CMAKE_HOST_WIN32)
    set(platform win)
    set(generator -G "MinGW Makefiles")
elseif(CMAKE_HOST_SYSTEM_NAME STREQUAL "Linux")
    set(platform linux)
else()
    message(FATAL_ERROR "Use cmake -S . -B <directory> on this platform")
endif()

set(profile release)
set(config Release)
if(action STREQUAL "debug")
    set(profile debug)
    set(config Debug)
elseif(action MATCHES "^(libs|headless|neutral|bench)$")
    set(profile "${action}")
    list(APPEND options -DBUILD_SIMULATOR_UI=OFF)
    if(action STREQUAL "libs")
        list(APPEND options -DBUILD_SIMULATOR=OFF)
    elseif(action STREQUAL "neutral")
        list(APPEND options -DNEXUS_BUILD_SCENARIOS=OFF)
    elseif(action STREQUAL "bench")
        list(APPEND options -DBUILD_TESTING=OFF -DECS_BUILD_BENCHMARKS=ON
            -DSEARCH_BUILD_BENCHMARKS=ON -DSIMULATION_BUILD_BENCHMARKS=ON)
    endif()
endif()

set(dir "${CMAKE_CURRENT_LIST_DIR}/build/${platform}/${profile}")
if(NOT DEFINED ENV{CMAKE_BUILD_PARALLEL_LEVEL})
    set(ENV{CMAKE_BUILD_PARALLEL_LEVEL} 4)
endif()
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${CMAKE_CURRENT_LIST_DIR}" -B "${dir}"
    ${generator} -DCMAKE_BUILD_TYPE=${config} ${options} COMMAND_ERROR_IS_FATAL ANY)

if(action MATCHES "^(release|debug|install)$")
    set(target --target space_sim)
endif()
execute_process(COMMAND "${CMAKE_COMMAND}" --build "${dir}" --config ${config}
    ${target} COMMAND_ERROR_IS_FATAL ANY)

if(action STREQUAL "install")
    execute_process(COMMAND "${CMAKE_COMMAND}" --install "${dir}" --config ${config}
        --prefix "${dir}/runtime" --component Runtime COMMAND_ERROR_IS_FATAL ANY)
elseif(action MATCHES "^(quick|test|headless|libs|neutral)$")
    if(action STREQUAL "quick")
        set(filter -E "^physics_tests$")
    endif()
    execute_process(COMMAND "${CMAKE_CTEST_COMMAND}" --test-dir "${dir}" -C ${config}
        --output-on-failure --no-tests=error ${filter} COMMAND_ERROR_IS_FATAL ANY)
endif()
