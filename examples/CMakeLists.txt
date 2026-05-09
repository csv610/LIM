cmake_minimum_required(VERSION 3.10)
project(lim_examples)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(LIM_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(LIBIGL_INCLUDE ${LIM_ROOT}/3rdparty/libigl/include)

find_package(Eigen3 REQUIRED)
find_path(EIGEN_INCLUDE_DIR Eigen/Core PATHS /opt/homebrew/include/eigen3 /usr/local/include/eigen3 /usr/include/eigen3)

include_directories(
    ${LIM_ROOT}/src
    ${LIBIGL_INCLUDE}
    ${EIGEN_INCLUDE_DIR}
)

set(EXAMPLE_SOURCES
    dense_mesh_example.cpp
    ${LIM_ROOT}/src/MeshDeformation2D.cpp
)

add_executable(dense_mesh_example ${EXAMPLE_SOURCES})

add_executable(energy_benchmark 
    energy_benchmark.cpp 
    ${LIM_ROOT}/src/MeshDeformation2D.cpp
)