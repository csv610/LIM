cmake_minimum_required(VERSION 3.10)
project(lim_viewer)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(LIM_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(LIBIGL_INCLUDE ${LIM_ROOT}/3rdparty/libigl/include)

find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)
find_package(glfw3 REQUIRED)
find_path(EIGEN_INCLUDE_DIR Eigen/Core PATHS /opt/homebrew/include/eigen3 /usr/local/include/eigen3 /usr/include/eigen3)

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${LIM_ROOT}/src
    ${LIBIGL_INCLUDE}
    ${EIGEN_INCLUDE_DIR}
    ${GLEW_INCLUDE_DIRS}
)

set(VIEWER_SOURCES
    main.cpp
    ${LIM_ROOT}/src/MeshDeformation2D.cpp
)

if(UNIX)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-deprecated-declarations -Wno-nonportable-include-path")
endif()

add_executable(lim_viewer ${VIEWER_SOURCES})

target_link_libraries(lim_viewer
    glfw
    GLEW::GLEW
    ${OPENGL_LIBRARIES}
)

if(APPLE)
    target_link_libraries(lim_viewer "-framework Cocoa" "-framework IOKit" "-framework CoreVideo")
endif()