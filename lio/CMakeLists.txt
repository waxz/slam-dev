# lio: 3-D lidar-inertial SLAM on fastmq (docs/lio_design.md). L0: the recording replay.
#   cmake -S lio -B lio/build -DCMAKE_BUILD_TYPE=Release && cmake --build lio/build -j
cmake_minimum_required(VERSION 3.16)
project(lio CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(Threads REQUIRED)
# fastmq (header only): a checkout next to this repository, or FASTMQ_INCLUDE_DIR
find_path(FASTMQ_INCLUDE_DIR fastmq/fastmq.hpp HINTS ${CMAKE_CURRENT_SOURCE_DIR}/../../fastmq/include $ENV{HOME}/.local/include)
if(NOT FASTMQ_INCLUDE_DIR)
  message(FATAL_ERROR "fastmq not found: set FASTMQ_INCLUDE_DIR")
endif()
add_executable(loader3d src/loader3d.cc)
target_include_directories(loader3d PRIVATE include ${FASTMQ_INCLUDE_DIR})
target_link_libraries(loader3d PRIVATE Threads::Threads rt)
target_compile_options(loader3d PRIVATE -O2 -Wall -Wextra -msse4.2)
