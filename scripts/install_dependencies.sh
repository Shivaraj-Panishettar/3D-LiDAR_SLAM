#!/bin/bash
# scripts/install_dependencies.sh - Install all required dependencies for Linux
# Tested on Ubuntu 22.04 LTS

set -e

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${BLUE}========================================${NC}"
echo -e "${BLUE}SLAM Perception - Dependency Installation${NC}"
echo -e "${BLUE}========================================${NC}"

# Check if running as root
if [ "$EUID" -eq 0 ]; then
  SUDO=""
else
  SUDO="sudo"
fi

# Update package lists
echo -e "${YELLOW}Updating package lists...${NC}"
$SUDO apt-get update

# Essential build tools
echo -e "${YELLOW}Installing build essentials...${NC}"
$SUDO apt-get install -y \
  build-essential \
  cmake \
  ninja-build \
  git \
  wget \
  curl \
  pkg-config

# C++ libraries
echo -e "${YELLOW}Installing C++ libraries...${NC}"
$SUDO apt-get install -y \
  libeigen3-dev \
  libboost-all-dev \
  libyaml-cpp-dev \
  libfmt-dev \
  libspdlog-dev

# PCL (Point Cloud Library)
echo -e "${YELLOW}Installing PCL...${NC}"
$SUDO apt-get install -y \
  libpcl-dev

# OpenCV
echo -e "${YELLOW}Installing OpenCV...${NC}"
$SUDO apt-get install -y \
  libopencv-dev

# Ceres Solver
echo -e "${YELLOW}Installing Ceres Solver dependencies...${NC}"
$SUDO apt-get install -y \
  libgoogle-glog-dev \
  libgflags-dev \
  libatlas-base-dev \
  libsuitesparse-dev

# Check if Ceres is installed
if ! pkg-config --exists ceres 2>/dev/null; then
  echo -e "${YELLOW}Building Ceres Solver from source...${NC}"
  cd /tmp
  git clone --depth 1 --branch 2.1.0 https://github.com/ceres-solver/ceres-solver.git
  cd ceres-solver
  mkdir -p build && cd build
  cmake -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_SHARED_LIBS=ON \
        -DBUILD_TESTING=OFF \
        -DBUILD_EXAMPLES=OFF \
        ..
  make -j$(nproc)
  $SUDO make install
  $SUDO ldconfig
  cd /tmp && rm -rf ceres-solver
fi

# g2o
echo -e "${YELLOW}Installing g2o dependencies...${NC}"
$SUDO apt-get install -y \
  libqt5opengl5-dev \
  qt5-qmake \
  libgl1-mesa-dev \
  libglew-dev

# Check if g2o is installed
if [ ! -f "/usr/local/lib/libg2o_core.so" ] && [ ! -f "/usr/lib/libg2o_core.so" ]; then
  echo -e "${YELLOW}Building g2o from source...${NC}"
  cd /tmp
  git clone --depth 1 https://github.com/RainerKuemmerle/g2o.git
  cd g2o
  mkdir -p build && cd build
  cmake -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_SHARED_LIBS=ON \
        ..
  make -j$(nproc)
  $SUDO make install
  $SUDO ldconfig
  cd /tmp && rm -rf g2o
fi

# ROS2 (optional - Humble)
echo ""
echo -e "${YELLOW}Do you want to install ROS2 Humble? (y/N)${NC}"
read -r install_ros

if [[ "$install_ros" =~ ^[Yy]$ ]]; then
  echo -e "${YELLOW}Installing ROS2 Humble...${NC}"
  
  # Add ROS2 repository
  $SUDO apt-get install -y software-properties-common
  $SUDO add-apt-repository universe
  $SUDO apt-get update
  $SUDO apt-get install -y curl gnupg lsb-release
  
  $SUDO curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | $SUDO tee /etc/apt/sources.list.d/ros2.list > /dev/null
  
  $SUDO apt-get update
  $SUDO apt-get install -y \
    ros-humble-ros-base \
    ros-humble-geometry-msgs \
    ros-humble-sensor-msgs \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-pcl-conversions \
    python3-colcon-common-extensions
  
  echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
fi

# CUDA (optional - for GPU acceleration)
echo ""
echo -e "${YELLOW}Do you want to check/install CUDA? (y/N)${NC}"
read -r install_cuda

if [[ "$install_cuda" =~ ^[Yy]$ ]]; then
  if command -v nvcc &> /dev/null; then
    echo -e "${GREEN}CUDA is already installed: $(nvcc --version | grep release)${NC}"
  else
    echo -e "${YELLOW}CUDA not found. Please install from: https://developer.nvidia.com/cuda-downloads${NC}"
    echo "For Ubuntu 22.04, you can use:"
    echo "  wget https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb"
    echo "  sudo dpkg -i cuda-keyring_1.1-1_all.deb"
    echo "  sudo apt-get update"
    echo "  sudo apt-get install cuda"
  fi
fi

# Create data directories
echo -e "${YELLOW}Creating data directories...${NC}"
mkdir -p data/datasets data/maps data/logs data/benchmarks

# Summary
echo ""
echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN}Dependency installation complete!${NC}"
echo -e "${GREEN}========================================${NC}"
echo ""
echo "Installed packages:"
echo "  - Build tools (cmake, ninja, git)"
echo "  - Eigen3"
echo "  - Boost"
echo "  - PCL"
echo "  - OpenCV"
echo "  - Ceres Solver"
echo "  - g2o"
if [[ "$install_ros" =~ ^[Yy]$ ]]; then
  echo "  - ROS2 Humble"
fi
echo ""
echo "Next steps:"
echo "  1. cd to project root"
echo "  2. Run: ./scripts/build.sh"
echo ""
