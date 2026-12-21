file(GLOB_RECURSE project_files
    "${PROJECT_ROOT}/include/*.hpp"
    "${PROJECT_ROOT}/include/*.tpp"
    "${PROJECT_ROOT}/src/*.hpp"
    "${PROJECT_ROOT}/src/*.cpp"
    "${PROJECT_ROOT}/tests/*.hpp"
    "${PROJECT_ROOT}/tests/*.cpp"
    "${PROJECT_ROOT}/benchmarks/*.cpp"
)

# SFML 2.6 использует camelCase API, изменить эти внешние имена проект не может.
set(allowed_external_identifiers
    asSeconds
    copyToImage
    fromUtf8
    toUtf8
    getLocalBounds
    getPixelsPtr
    getRadius
    getSize
    isKeyPressed
    isOpen
    loadFromFile
    mouseButton
    mouseMove
    mouseWheelScroll
    pollEvent
    setCharacterSize
    setColor
    setFillColor
    setFont
    setOrigin
    setOutlineColor
    setOutlineThickness
    setPoint
    setPosition
    setRotation
    setScale
    setSmooth
    setString
    setTitle
    setKeyRepeatEnabled
    setVerticalSyncEnabled
    setView
    # Стандартный метод numeric_limits.
    quiet_NaN
    # Имена внешних DOM/SVG API в автономном учебном HTML-демо.
    viewBox
    querySelectorAll
    getElementById
    forEach
    textContent
    clearInterval
    setInterval
)

foreach(project_file IN LISTS project_files)
    file(RELATIVE_PATH project_path "${PROJECT_ROOT}" "${project_file}")
    if(NOT project_path MATCHES "^[a-z][a-z0-9_]*(/[a-z][a-z0-9_]*)*/[a-z][a-z0-9]*(_[a-z0-9]+)*[.](hpp|tpp|cpp)$")
        message(FATAL_ERROR "Project source path must use snake_case: ${project_path}")
    endif()
    if(project_path MATCHES "^src/[^/]+$" AND NOT project_path STREQUAL "src/main.cpp")
        message(FATAL_ERROR "Only main.cpp may be located directly in src: ${project_path}")
    endif()

    file(READ "${project_file}" source_text)
    string(REGEX MATCHALL
        "(^|[^A-Za-z0-9_])[a-z][A-Za-z0-9_]*[A-Z][A-Za-z0-9_]*"
        raw_identifiers
        "${source_text}"
    )

    foreach(raw_identifier IN LISTS raw_identifiers)
        string(REGEX REPLACE "^[^A-Za-z0-9_]" "" identifier "${raw_identifier}")
        list(FIND allowed_external_identifiers "${identifier}" allowed_index)

        if(allowed_index EQUAL -1)
            message(FATAL_ERROR
                "Project camelCase identifier '${identifier}' found in ${project_file}"
            )
        endif()
    endforeach()
endforeach()

message(STATUS "Project identifiers use snake_case; PascalCase types are preserved")
