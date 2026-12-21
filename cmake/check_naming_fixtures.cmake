# Исключённые из проекта фикстуры создаются только в каталоге сборки.
foreach(probe IN ITEMS "src/sim/BadName.cpp" "include/sim/BadName.hpp")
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
