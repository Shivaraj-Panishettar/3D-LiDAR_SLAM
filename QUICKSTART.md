# SLAM Perception System - Linux Build & Test Instructions

## Prerequisites

### Minimum Requirements (Ubuntu 20.04/22.04)

```bash
# Essential build tools
sudo apt-get update
sudo apt-get install -y build-essential cmake git

# Eigen3 (REQUIRED - only mandatory dependency)
sudo apt-get install -y libeigen3-dev
```

### Optional Dependencies (for full features)

```bash
# PCL (Point Cloud Library) - for advanced point cloud processing
sudo apt-get install -y libpcl-dev

# OpenCV - for visualization
sudo apt-get install -y libopencv-dev

# Boost - for additional utilities
sudo apt-get install -y libboost-all-dev
```

---

## Quick Start

### 1. Clone/Copy the Project

```bash
# If using git
git clone <repository-url> slam-perception
cd slam-perception

# Or if you have the folder already
cd /path/to/3D-LiDAR_SLAM
```

### 2. Build the Project

```bash
# Create build directory
mkdir -p build && cd build

# Configure with CMake
cmake ..

# Build (use -j for parallel compilation)
make -j$(nproc)
```

### 3. Run Tests

```bash
# From build directory
./bin/slam_tests
```

Expected output:
```
========================================
SLAM Perception System - Unit Tests
========================================

Running tests...

  Testing pose3d_operations... PASSED
  Testing ring_buffer... PASSED
  Testing configuration... PASSED
  Testing slam_core_init... PASSED
  Testing slam_processing... PASSED
  Testing sensor_interface... PASSED
  Testing gaussian_primitive... PASSED
  Testing gaussian_map... PASSED
  Testing v2x_export... PASSED
  Testing preprocessing... PASSED

========================================
Results: 10 passed, 0 failed
========================================
```

### 4. Run SLAM System (Test Mode)

```bash
# From build directory - runs with synthetic data
./bin/slam_main --test-mode

# Or with custom config
./bin/slam_main --config ../config/default.yaml --test-mode
```

---

## Alternative: Using Build Script

```bash
# Make scripts executable
chmod +x scripts/*.sh

# Run build script
./scripts/build.sh

# Run tests
./scripts/run_tests.sh
```

---

## Build Options

```bash
# Debug build
cmake -DCMAKE_BUILD_TYPE=Debug ..

# Release build (default)
cmake -DCMAKE_BUILD_TYPE=Release ..

# Specify Jetson Orin platform
cmake -DJETSON_ORIN=ON ..
```

---

## Command-Line Options

```bash
./bin/slam_main --help

Usage: slam_main [options]
Options:
  --config <path>   Path to configuration file
  --mode <mode>     SLAM mode: realtime or offline
  --help            Show help message
  --health-check    Run health check and exit
  --test-mode       Run in test mode with synthetic data
```

---

## Troubleshooting

### Eigen3 not found
```bash
sudo apt-get install libeigen3-dev
```

### CMake version too old
```bash
# Ubuntu 18.04 may have old CMake
sudo apt-get install -y software-properties-common
sudo add-apt-repository ppa:kitware/ppa
sudo apt-get update
sudo apt-get install cmake
```

### Build fails with linker errors
```bash
# Make sure pthread is available
sudo apt-get install -y build-essential
```

---

## Project Structure Summary

```
slam-perception/
├── CMakeLists.txt          # Main build config
├── config/
│   └── default.yaml        # Default configuration
├── src/
│   ├── slam_main.cpp       # Main executable
│   ├── core/               # SLAM algorithms
│   ├── middleware/         # Ring buffer, watchdog
│   └── utils/              # Logger, config parser
├── tests/
│   └── unit_tests/         # Unit tests
└── scripts/
    ├── build.sh            # Build script
    └── run_tests.sh        # Test runner
```

---

## What Gets Built

| Binary | Description |
|--------|-------------|
| `bin/slam_main` | Main SLAM application |
| `bin/slam_tests` | Unit test suite |
