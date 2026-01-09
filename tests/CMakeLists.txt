# SLAM Perception System - CMakeLists.txt for tests

# Unit tests CMakeLists
cmake_minimum_required(VERSION 3.20)

# Find required packages
find_package(Eigen3 3.4 REQUIRED)

# Unit tests
add_executable(unit_tests
  unit_tests/test_slam_core.cpp
)

target_include_directories(unit_tests PRIVATE
  ${CMAKE_SOURCE_DIR}/src
  ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(unit_tests PRIVATE
  slam_core_lib
  slam_middleware_lib
  slam_utils_lib
  Eigen3::Eigen
)

# Add to CTest
add_test(NAME unit_tests COMMAND unit_tests)

# Integration tests (placeholder)
# add_subdirectory(integration_tests)
# add_subdirectory(performance_tests)
