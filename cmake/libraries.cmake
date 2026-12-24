foreach(target IN ITEMS ecs_core dense_storage binary_heap)
    add_library(${target} INTERFACE)
    target_include_directories(${target} INTERFACE include)
    target_compile_features(${target} INTERFACE cxx_std_20)
endforeach()

add_library(graph_core INTERFACE)
target_link_libraries(graph_core INTERFACE dense_storage)

add_library(search_core INTERFACE)
target_link_libraries(search_core INTERFACE graph_core binary_heap)
