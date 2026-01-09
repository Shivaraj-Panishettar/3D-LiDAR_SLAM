# SLAM Perception System

A production-ready Gaussian-splatting LiDAR SLAM system for V2X autonomous driving and military vehicle navigation.

## Features

- ✅ **Unified dual-mode architecture** (offline HD mapping + real-time SLAM)
- ✅ **Confidence-based loss** for adversarial robustness
- ✅ **Jetson Orin optimized** (<50ms latency, FP16 quantization)
- ✅ **Production deployment patterns** (containerized, auto-recovery, watchdog)
- ✅ **V2X HD map export** (GeoJSON, geo-referenced)
- ✅ **Military resilience** (GPS-denied navigation, dead-reckoning fallback)

## Quick Start

### Prerequisites

**Linux (Ubuntu 22.04 LTS recommended):**

```bash
# Install dependencies
./scripts/install_dependencies.sh

# Or manually install required packages:
sudo apt-get install -y \
  build-essential cmake ninja-build \
  libeigen3-dev libboost-all-dev libpcl-dev \
  libopencv-dev libyaml-cpp-dev libfmt-dev
```

### Building

```bash
# Standard build
./scripts/build.sh

# Debug build
./scripts/build.sh debug

# Clean build
./scripts/build.sh --clean

# Build with benchmarks
./scripts/build.sh --benchmarks
```

### Running Tests

```bash
./scripts/run_tests.sh
```

### Running the SLAM System

```bash
# Real-time mode
./build/bin/slam_core --config config/default.yaml

# Offline mapping mode
./build/bin/offline_mapper --config config/offline_hd_mapping.yaml

# With custom config
./build/bin/slam_core --config config/jetson_orin_32gb.yaml
```

## Project Structure

```
slam-perception-master/
├── src/                    # Source code
│   ├── core/               # Core SLAM algorithms
│   ├── sensors/            # Sensor drivers (LiDAR, IMU, GNSS)
│   ├── algorithms/         # Feature extraction, registration
│   ├── middleware/         # ROS2 wrapper, watchdog, telemetry
│   └── utils/              # Utilities (logging, config, timing)
├── config/                 # Configuration files
├── docker/                 # Docker deployment
├── scripts/                # Build and deployment scripts
├── tests/                  # Unit and integration tests
├── docs/                   # Documentation
└── evaluation/             # Benchmarking scripts
```

## Configuration

Key configuration options in `config/default.yaml`:

```yaml
slam:
  mode: "realtime"          # or "offline" for HD mapping
  input_rate_hz: 10         # LiDAR input frequency

preprocessing:
  voxel_size_realtime_m: 0.5  # Voxel size for downsampling

gaussian_map:
  max_gaussians_realtime: 50000

hardware:
  use_fp16: false           # Enable for Jetson
```

## Docker Deployment

```bash
# Build Docker image
docker build -f docker/Dockerfile.jetson_orin -t slam:latest .

# Run with Docker Compose
docker-compose -f docker/docker-compose.yml up
```

## Key Algorithms

### Confidence-Weighted Loss (Novel Contribution)

The system uses a novel confidence-weighted loss function that provides:
- Differentiable robustness to dynamic/noisy points
- Automatic down-weighting of low-confidence measurements
- Graceful degradation in challenging conditions

See `src/algorithms/loss_functions/confidence_loss.hpp` for implementation.

### Gaussian Splatting for LiDAR

Point clouds are represented as 3D Gaussians with:
- Position, scale, and rotation
- Per-Gaussian confidence scores
- Tile-based spatial organization for GPU efficiency

## Performance Targets

| Metric | Target | Platform |
|--------|--------|----------|
| Latency | <50ms | Jetson Orin 32GB |
| Memory | <18GB | Real-time mode |
| ATE | <0.1% | KITTI benchmark |
| Uptime | 99.5% | Mission-critical |

## Documentation

- [Architecture Overview](docs/ARCHITECTURE.md)
- [Algorithm Details](docs/ALGORITHM_DETAILS.md)
- [Jetson Deployment](docs/JETSON_DEPLOYMENT.md)
- [V2X Integration](docs/V2X_INTEGRATION.md)
- [API Reference](docs/API_REFERENCE.md)

## License

Apache 2.0

## Citation

If you use this work in your research, please cite:
```bibtex
@software{slam_perception,
  title = {Gaussian-Splatting LiDAR SLAM},
  year = {2026},
  url = {https://github.com/example/slam-perception}
}
```
