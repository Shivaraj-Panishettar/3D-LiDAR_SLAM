#!/bin/bash
# scripts/build.sh - Platform-aware build script for SLAM Perception System
# Usage: ./scripts/build.sh [debug|release] [--clean] [--tests] [--benchmarks]

set -e

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

# Defaults
BUILD_TYPE="Release"
CLEAN_BUILD=false
BUILD_TESTS=true
BUILD_BENCHMARKS=false
NUM_JOBS=$(nproc 2>/dev/null || echo 4)

# Parse arguments
while [[ $# -gt 0 ]]; do
  case $1 in
    debug|Debug)
      BUILD_TYPE="Debug"
      shift
      ;;
    release|Release)
      BUILD_TYPE="Release"
      shift
      ;;
    --clean|-c)
      CLEAN_BUILD=true
      shift
      ;;
    --tests|-t)
      BUILD_TESTS=true
      shift
      ;;
    --no-tests)
      BUILD_TESTS=false
      shift
      ;;
    --benchmarks|-b)
      BUILD_BENCHMARKS=true
      shift
      ;;
    --jobs|-j)
      NUM_JOBS="$2"
      shift 2
      ;;
    --help|-h)
      echo "Usage: $0 [debug|release] [--clean] [--tests] [--benchmarks] [--jobs N]"
      echo ""
      echo "Options:"
      echo "  debug, release   Build type (default: Release)"
      echo "  --clean, -c      Clean build directory before building"
      echo "  --tests, -t      Build unit tests (default: on)"
      echo "  --no-tests       Skip building tests"
      echo "  --benchmarks, -b Build benchmarks"
      echo "  --jobs N, -j N   Number of parallel jobs (default: auto)"
      echo "  --help, -h       Show this help"
      exit 0
      ;;
    *)
      echo -e "${RED}Unknown option: $1${NC}"
      exit 1
      ;;
  esac
done

# Project root
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
BUILD_DIR="${PROJECT_ROOT}/build"

echo -e "${BLUE}========================================${NC}"
echo -e "${BLUE}SLAM Perception System - Build Script${NC}"
echo -e "${BLUE}========================================${NC}"
echo ""
echo -e "Build type:    ${GREEN}${BUILD_TYPE}${NC}"
echo -e "Build tests:   ${GREEN}${BUILD_TESTS}${NC}"
echo -e "Build benchmarks: ${GREEN}${BUILD_BENCHMARKS}${NC}"
echo -e "Parallel jobs: ${GREEN}${NUM_JOBS}${NC}"
echo ""

# Clean if requested
if [ "$CLEAN_BUILD" = true ]; then
  echo -e "${YELLOW}Cleaning build directory...${NC}"
  rm -rf "$BUILD_DIR"
fi

# Create build directory
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"

# Detect platform
PLATFORM_FLAGS=""
if [ -f "/etc/nv_jetson_release" ]; then
  echo -e "${GREEN}Detected Jetson Orin platform${NC}"
  PLATFORM_FLAGS="-DJETSON_ORIN=ON"
else
  echo -e "${GREEN}Detected Desktop platform${NC}"
  PLATFORM_FLAGS="-DJETSON_ORIN=OFF"
fi

# Configure with CMake
echo ""
echo -e "${BLUE}Configuring with CMake...${NC}"
cmake \
  -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
  -DBUILD_TESTS="${BUILD_TESTS}" \
  -DBUILD_BENCHMARKS="${BUILD_BENCHMARKS}" \
  ${PLATFORM_FLAGS} \
  ..

# Build
echo ""
echo -e "${BLUE}Building with ${NUM_JOBS} parallel jobs...${NC}"
cmake --build . -j "${NUM_JOBS}"

# Report
echo ""
echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}Build completed successfully!${NC}"
echo -e "${GREEN}========================================${NC}"
echo ""
echo "Binaries located in: ${BUILD_DIR}/bin"
echo "Libraries located in: ${BUILD_DIR}/lib"

# Run tests if built
if [ "$BUILD_TESTS" = true ] && [ -f "${BUILD_DIR}/bin/unit_tests" ]; then
  echo ""
  echo -e "${YELLOW}Run tests with: cd ${BUILD_DIR} && ctest --output-on-failure${NC}"
fi
