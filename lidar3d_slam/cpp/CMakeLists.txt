cmake_minimum_required(VERSION 3.16)
project(lidar3d_slam CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
option(L3D_ENABLE_ASAN "AddressSanitizer + UndefinedBehaviorSanitizer" OFF)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenMP)  # optional: parallel correspondence search in the ICP

# header-only library: include/l3d/*.hpp (Eigen is the only dependency)
add_library(l3d INTERFACE)
target_include_directories(l3d INTERFACE include)
find_package(Threads REQUIRED) # the bag reader's chunks
target_link_libraries(l3d INTERFACE Eigen3::Eigen Threads::Threads)
if(OpenMP_CXX_FOUND)
  target_link_libraries(l3d INTERFACE OpenMP::OpenMP_CXX)
endif()
# no floating-point contraction, as in slam-dev's cpp_frontend: results depend on the arithmetic only
target_compile_options(l3d INTERFACE -Wall -Wextra -ffp-contract=off)
if(L3D_ENABLE_ASAN)
  target_compile_options(l3d INTERFACE -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(l3d INTERFACE -fsanitize=address,undefined)
else()
  target_compile_options(l3d INTERFACE -O3)
endif()

add_executable(slam3d src/slam3d.cc)
target_link_libraries(slam3d PRIVATE l3d)

# slam3d live on the lio topics (slam-dev lio/include/lio_msgs.hpp), as the web UI runs it; needs fastmq (header only): a
# checkout next to slam-dev, or FASTMQ_INCLUDE_DIR
find_path(FASTMQ_INCLUDE_DIR fastmq/fastmq.hpp HINTS ${CMAKE_CURRENT_SOURCE_DIR}/../../../fastmq/include $ENV{HOME}/.local/include)
if(FASTMQ_INCLUDE_DIR)
  add_executable(slam3d_fastmq src/slam3d_fastmq.cc)
  target_include_directories(slam3d_fastmq PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../lio/include)
  target_include_directories(slam3d_fastmq SYSTEM PRIVATE ${FASTMQ_INCLUDE_DIR})
  target_link_libraries(slam3d_fastmq PRIVATE l3d rt)
  target_compile_options(slam3d_fastmq PRIVATE -msse4.2)
else()
  message(STATUS "fastmq not found: slam3d_fastmq (the web UI's front end) is not built")
endif()

enable_testing()
add_executable(test_l3d tests/test_l3d.cc)
target_link_libraries(test_l3d PRIVATE l3d)
add_test(NAME l3d COMMAND test_l3d)
