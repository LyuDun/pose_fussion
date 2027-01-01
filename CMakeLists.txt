cmake_minimum_required(VERSION 3.1.0)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 11)
project(pose_fussion)

set(CMAKE_BUILD_TYPE "Release")

# 设置编译器选项
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3")

set(OUT_PUT_PATH ${CMAKE_CURRENT_SOURCE_DIR}/output/)
set(EXECUTABLE_OUTPUT_PATH ${OUT_PUT_PATH}/bin/)
set(LIBRARY_OUTPUT_PATH ${OUT_PUT_PATH}/lib/)

#Eigen3
set(Eigen3_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen-3.3.7/share/eigen3/cmake)
find_package(Eigen3 3.3.7 REQUIRED NO_MODULE)
set(LIB_DIR_EIGEN   "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen-3.3.7")
set(EIGEN_INCLUDE_DIR "${ROOT_CMAKE_DIR}${THIRD_PARTY}/eigen-3.3.7/include/eigen3")
message("Found Eigen version ${Eigen3_VERSION}: ${Eigen3_DIR} ${EIGEN_INCLUDE_DIR}")

add_subdirectory(third_party)

file(GLOB_RECURSE TEST_FILE_SRCS 
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/riekf.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/sensor_health.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/raw_data_adapter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/utm_convert.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/pose_fussion.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/static_imu_init.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/pose_fussion_wrapper.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/test_file.cpp"
)
file(GLOB_RECURSE TEST_IO_SRCS 
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/riekf.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/sensor_health.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/raw_data_adapter.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/utm_convert.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/pose_fussion.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/static_imu_init.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/pose_fussion_wrapper.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/src/test_io.cpp"
)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/pose_fussion/include/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen-3.3.7/include/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/third_party/utm/)

add_executable(test_file ${TEST_FILE_SRCS})
add_dependencies(test_file utmlib)
target_link_libraries(test_file ${POSE_FUSSION_LIBS} utmlib Eigen3::Eigen stdc++)

add_executable(test_io ${TEST_IO_SRCS})
add_dependencies(test_io utmlib)
target_link_libraries(test_io ${POSE_FUSSION_LIBS} utmlib Eigen3::Eigen stdc++)