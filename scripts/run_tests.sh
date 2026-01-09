#!/bin/bash
# scripts/run_tests.sh - Run all tests

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
BUILD_DIR="${PROJECT_ROOT}/build"

# Colors
GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${BLUE}========================================${NC}"
echo -e "${BLUE}SLAM Perception System - Test Runner${NC}"
echo -e "${BLUE}========================================${NC}"

# Check if build exists
if [ ! -d "$BUILD_DIR" ]; then
  echo -e "${YELLOW}Build directory not found. Building first...${NC}"
  "$SCRIPT_DIR/build.sh" --tests
fi

cd "$BUILD_DIR"

# Run CTest
echo ""
echo -e "${YELLOW}Running CTest...${NC}"
ctest --output-on-failure -j$(nproc)

# Run unit tests directly for more detailed output
if [ -f "${BUILD_DIR}/bin/unit_tests" ]; then
  echo ""
  echo -e "${YELLOW}Running unit tests...${NC}"
  "${BUILD_DIR}/bin/unit_tests"
fi

echo ""
echo -e "${GREEN}All tests completed!${NC}"
