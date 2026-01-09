cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(slam_perception VERSION 1.0.0 LANGUAGES CXX)

# ============================================================================
# PROJECT SETTINGS
# ============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Build output directories
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

# Platform detection
if(NOT DEFINED JETSON_ORIN)
  if(EXISTS "/etc/nv_jetson_release")
    set(JETSON_ORIN TRUE)
    message(STATUS "Detected Jetson Orin platform")
  else()
    set(JETSON_ORIN FALSE)
    message(STATUS "Desktop platform detected")
  endif()
endif()

# Build type
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

# ============================================================================
# COMPILER FLAGS
# ============================================================================

if(CMAKE_BUILD_TYPE STREQUAL "Release")
  set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")
elseif(CMAKE_BUILD_TYPE STREQUAL "Debug")
  set(CMAKE_CXX_FLAGS_DEBUG "-g -O0")
endif()

# Warning flags
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wpedantic")

# ============================================================================
# DEPENDENCIES
# ============================================================================

# Eigen3 (required)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
if(Eigen3_FOUND)
  message(STATUS "Eigen3 found: ${EIGEN3_INCLUDE_DIR}")
else()
  message(FATAL_ERROR "Eigen3 not found. Install with: sudo apt install libeigen3-dev")
endif()

# Optional: PCL
find_package(PCL QUIET COMPONENTS common io filters)
if(PCL_FOUND)
  message(STATUS "PCL found")
  add_definitions(-DHAS_PCL)
else()
  message(STATUS "PCL not found (optional)")
endif()

# Optional: OpenCV
find_package(OpenCV QUIET)
if(OpenCV_FOUND)
  message(STATUS "OpenCV found")
  add_definitions(-DHAS_OPENCV)
else()
  message(STATUS "OpenCV not found (optional)")
endif()

# Threads
find_package(Threads REQUIRED)

# ============================================================================
# SOURCE LIBRARIES
# ============================================================================

# Utils library
add_library(slam_utils INTERFACE)
target_include_directories(slam_utils INTERFACE
  ${CMAKE_SOURCE_DIR}/src
)

# Core library (header-only for now)
add_library(slam_core STATIC
  src/core/src/slam_core.cpp
  src/core/src/sensor_interface.cpp
)
target_include_directories(slam_core PUBLIC
  ${CMAKE_SOURCE_DIR}/src
  ${CMAKE_SOURCE_DIR}/src/core/include
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(slam_core PUBLIC
  Eigen3::Eigen
  Threads::Threads
)

# ============================================================================
# EXECUTABLES
# ============================================================================

# Main SLAM executable
add_executable(slam_main src/slam_main.cpp)
target_link_libraries(slam_main PRIVATE slam_core)

# Standalone test executable (no external test framework needed)
add_executable(slam_tests tests/unit_tests/test_slam_core.cpp)
target_include_directories(slam_tests PRIVATE
  ${CMAKE_SOURCE_DIR}/src
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(slam_tests PRIVATE
  slam_core
  Eigen3::Eigen
  Threads::Threads
)

# ============================================================================
# TESTING
# ============================================================================

enable_testing()
add_test(NAME SLAMUnitTests COMMAND slam_tests)

# ============================================================================
# INSTALLATION
# ============================================================================

install(TARGETS slam_main slam_tests
  RUNTIME DESTINATION bin
)

# ============================================================================
# STATUS SUMMARY
# ============================================================================

message(STATUS "")
message(STATUS "=== SLAM Perception Build Configuration ===")
message(STATUS "Build type:     ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ standard:   ${CMAKE_CXX_STANDARD}")
message(STATUS "Jetson Orin:    ${JETSON_ORIN}")
message(STATUS "Eigen3:         ${EIGEN3_INCLUDE_DIR}")
message(STATUS "PCL:            ${PCL_FOUND}")
message(STATUS "OpenCV:         ${OpenCV_FOUND}")
message(STATUS "")
