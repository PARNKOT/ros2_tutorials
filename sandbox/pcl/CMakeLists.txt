cmake_minimum_required(VERSION 3.16)

project(clustering LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PCL 1.14 REQUIRED COMPONENTS
    common
    io
    filters
    features
    search
    kdtree
    segmentation
    sample_consensus
    visualization
)

add_executable(clustering clustering.cpp)

target_include_directories(clustering PRIVATE
    ${PCL_INCLUDE_DIRS}
)

target_link_directories(clustering PRIVATE
    ${PCL_LIBRARY_DIRS}
)

target_compile_options(clustering PRIVATE
    ${PCL_DEFINITIONS}
)

target_link_libraries(clustering PRIVATE
    ${PCL_LIBRARIES}
)
