cmake_minimum_required(VERSION 3.10)
project(pose_fusion VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

option(POSE_FUSION_BUILD_EXAMPLES "Build dataset CLI runner" ON)

add_library(pose_fusion STATIC
    src/riekf.cpp
    src/guards.cpp
    src/pose_fusion.cpp
    src/pose_fusion_c.cpp
)

target_include_directories(pose_fusion PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(pose_fusion PRIVATE -O3 -Wall -Wextra)
endif()

if(POSE_FUSION_BUILD_EXAMPLES)
    add_executable(pose_fusion_cli examples/run_dataset.cpp)
    target_link_libraries(pose_fusion_cli PRIVATE pose_fusion)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(pose_fusion_cli PRIVATE -O3 -Wall -Wextra)
    endif()
    set_target_properties(pose_fusion_cli PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/output/bin
    )
endif()
