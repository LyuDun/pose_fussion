cmake_minimum_required(VERSION 3.1.0)

project(utmlib)

include_directories(${CMAKE_CURRENT_LIST_DIR}/utm/)
file(GLOB_RECURSE PRODUCT_LIST
    "${CMAKE_CURRENT_SOURCE_DIR}/utm/tranmerc.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/utm/utm.cc"
)
list(APPEND SRC_LIST ${PRODUCT_LIST})
message(${PRODUCT_LIST})

# 生成静态库文件
ADD_LIBRARY(utmlib STATIC ${SRC_LIST})