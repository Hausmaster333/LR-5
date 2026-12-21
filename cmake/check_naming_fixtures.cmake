# Исключённые из проекта фикстуры создаются только в каталоге сборки.
foreach(probe IN ITEMS
    "src/sim/BadName.cpp" "include/sim/BadName.hpp"
    "src/sim/BadName.tpp" "tests/BadName.tpp" "benchmarks/BadName.hpp" "include/sim/BadName.cpp"
    "tests/nested__/sample.cpp" "tests/double__word.cpp" "include/trailing_/sample.hpp"
    "benchmarks/wrong_extension.CPP"
)
    file(REMOVE_RECURSE "${FIXTURE_ROOT}")
    file(WRITE "${FIXTURE_ROOT}/${probe}" "")
    execute_process(COMMAND "${CMAKE_COMMAND}" "-DPROJECT_ROOT=${FIXTURE_ROOT}"
        -P "${PROJECT_ROOT}/cmake/CheckNaming.cmake"
        RESULT_VARIABLE status ERROR_VARIABLE message)
    if(status EQUAL 0 OR NOT message MATCHES "must use snake_case")
        message(FATAL_ERROR "Naming fixture did not detect ${probe}: ${message}")
    endif()
endforeach()
file(REMOVE_RECURSE "${FIXTURE_ROOT}")
file(WRITE "${FIXTURE_ROOT}/src/main.cpp" "int main() {}")
file(WRITE "${FIXTURE_ROOT}/benchmarks/check_path/sample.hpp" "#pragma once")
file(WRITE "${FIXTURE_ROOT}/tests/fixture_impl/value.tpp" "#pragma once")
execute_process(COMMAND "${CMAKE_COMMAND}" "-DPROJECT_ROOT=${FIXTURE_ROOT}"
    -P "${PROJECT_ROOT}/cmake/CheckNaming.cmake" RESULT_VARIABLE positive_status)
file(REMOVE_RECURSE "${FIXTURE_ROOT}")
if(NOT positive_status EQUAL 0)
    message(FATAL_ERROR "Valid naming fixtures were rejected")
endif()
