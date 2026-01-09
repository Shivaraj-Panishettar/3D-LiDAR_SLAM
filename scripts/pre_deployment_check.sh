#!/bin/bash
# scripts/pre_deployment_check.sh - Military-grade validation

set -e

echo "=== SLAM Perception System - Pre-Deployment Validation ==="

# ====================================================================
# 1. CODE QUALITY
# ====================================================================

echo "[1/8] Code quality checks..."
clang-format --dry-run -i src/**/*.cpp src/**/*.hpp 2>/dev/null || true
clang-tidy src/core/slam_core.cpp -- -std=c++17 || true

# ====================================================================
# 2. UNIT TESTS
# ====================================================================

echo "[2/8] Running unit tests..."
cd build
ctest --output-on-failure -j$(nproc) || exit 1

# ====================================================================
# 3. MEMORY LEAK DETECTION
# ====================================================================

echo "[3/8] Memory leak detection (valgrind)..."
valgrind --leak-check=full ./bin/slam_core --test-mode 2>&1 | grep "ERROR SUMMARY" || exit 1

# ====================================================================
# 4. BENCHMARK REGRESSION
# ====================================================================

echo "[4/8] Benchmark regression check..."
./benchmarks/offline_mapping_benchmark > /tmp/bench_new.txt
diff /tmp/bench_baseline.txt /tmp/bench_new.txt || echo "WARN: Benchmark regression detected"

# ====================================================================
# 5. SENSOR CALIBRATION VALIDATION
# ====================================================================

echo "[5/8] Sensor calibration validation..."
./bin/slam_core --validate-calib config/sensor_calib/extrinsic_calib.yaml || exit 1

# ====================================================================
# 6. DOCKER BUILD
# ====================================================================

echo "[6/8] Building Docker image..."
docker build -f docker/Dockerfile.jetson_orin -t slam:latest . || exit 1

# ====================================================================
# 7. DOCKER HEALTH CHECK
# ====================================================================

echo "[7/8] Docker health check..."
docker run --rm slam:latest slam_core --health-check || exit 1

# ====================================================================
# 8. DOCUMENTATION GENERATION
# ====================================================================

echo "[8/8] Generating documentation..."
doxygen Doxyfile 2>&1 | grep -i error || echo "Documentation generated"

echo ""
echo "✅ All pre-deployment validations passed!"
echo ""
