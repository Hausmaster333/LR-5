cmake_minimum_required(VERSION 3.20)

file(GLOB_RECURSE project_files LIST_DIRECTORIES false
    "${PROJECT_ROOT}/include/*"
    "${PROJECT_ROOT}/src/*"
    "${PROJECT_ROOT}/tests/*"
    "${PROJECT_ROOT}/benchmarks/*"
)
set(casefold_paths)

# SFML 2.6 использует camelCase API, изменить эти внешние имена проект не может.
set(allowed_external_identifiers
    asSeconds
    copyToImage
    findCharacterPos
    fromUtf8
    toUtf8
    generateMipmap
    hasFocus
    isAvailable
    loadFromMemory
    setUniform
    transformPoint
    setPixel
    setSize
    loadFromImage
    blendMode
    setRepeated
    getScale
    # Встроенные переменные, типы и функции GLSL 1.20.
    sampler2D
    texture2D
    gl_FragCoord
    gl_FragColor
    getLocalBounds
    getPixel
    getPosition
    getPixelsPtr
    getRadius
    getString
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
    saveToFile
    setVisible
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
    string(TOLOWER "${project_path}" casefold_path)
    if(NOT casefold_path MATCHES "[.](hpp|tpp|cpp)$")
        continue()
    endif()
    if(casefold_path IN_LIST casefold_paths)
        message(FATAL_ERROR "Case-folded source path collision: ${project_path}")
    endif()
    list(APPEND casefold_paths "${casefold_path}")
    if(NOT project_path MATCHES "^[a-z][a-z0-9]*(_[a-z0-9]+)*(/[a-z][a-z0-9]*(_[a-z0-9]+)*)*/[a-z][a-z0-9]*(_[a-z0-9]+)*[.](hpp|tpp|cpp)$")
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
