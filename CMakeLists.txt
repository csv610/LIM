cmake_minimum_required(VERSION 3.10)
project(LIM)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(LIM_ROOT ${CMAKE_CURRENT_SOURCE_DIR})
set(LIBIGL_INCLUDE ${LIM_ROOT}/3rdparty/libigl/include)

find_package(Eigen3 REQUIRED)
find_path(EIGEN_INCLUDE_DIR Eigen/Core PATHS /opt/homebrew/include/eigen3 /usr/local/include/eigen3 /usr/include/eigen3)

include_directories(
    ${LIM_ROOT}/src
    ${LIBIGL_INCLUDE}
    ${EIGEN_INCLUDE_DIR}
)

add_library(lim
    src/MeshDeformation2D.cpp
    src/Mesh.h
)

add_executable(dense_mesh_example
    examples/dense_mesh_example.cpp
)

target_link_libraries(dense_mesh_example lim)

add_executable(energy_benchmark
    examples/energy_benchmark.cpp
)

target_link_libraries(energy_benchmark lim)

add_executable(test_steps
    examples/test_steps.cpp
)

target_link_libraries(test_steps lim)

find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)

find_path(GLFW_INCLUDE_DIR GLFW/glfw3.h PATHS /opt/homebrew/include /usr/local/include)
find_library(GLFW_LIBRARY glfw PATHS /opt/homebrew/lib /usr/local/lib)

if(GLFW_INCLUDE_DIR AND GLFW_LIBRARY)
    if(UNIX)
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-deprecated-declarations -Wno-nonportable-include-path")
    endif()

    include_directories(
        ${GLEW_INCLUDE_DIRS}
        ${GLFW_INCLUDE_DIR}
    )

    add_executable(lim_viewer
        viewer/main.cpp
    )

    target_link_libraries(lim_viewer
        lim
        ${GLFW_LIBRARY}
        GLEW::GLEW
        ${OPENGL_LIBRARIES}
    )

    if(APPLE)
        target_link_libraries(lim_viewer "-framework Cocoa" "-framework IOKit" "-framework CoreVideo")
    endif()
endif()