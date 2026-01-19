# ROS2 Wall Detection and Segmentation Workspace

> **Complete documentation for ROS2-based wall detection, segmentation, and reconstruction system**

## 📋 Table of Contents

- [Overview](#overview)
- [System Requirements](#system-requirements)
- [Installation](#installation)
- [Workspace Structure](#workspace-structure)
- [Environment Setup](#environment-setup)
- [Building the Workspace](#building-the-workspace)
- [Package Details](#package-details)
- [Usage Guide](#usage-guide)
- [Testing](#testing)
- [Troubleshooting](#troubleshooting)
- [Additional Resources](#additional-resources)

---

## Overview

This ROS2 workspace contains a complete system for detecting, segmenting, and reconstructing walls from sensor data. The workspace includes:

- **mmr_wall_detection**: ROS2 service for wall detection from PointCloud2 or OccupancyGrid data
- **wall_segmentation**: Wall segmentation and reconstruction utilities
- **wall_segmentation_interfaces**: Custom ROS2 service interfaces
- **YOLO-based detection**: Machine learning model for wall prediction

### Key Features

- 🎯 Nav2 compatible wall detection service
- 🔍 Support for both PointCloud2 and OccupancyGrid inputs
- 🧩 PCL-based wall segmentation and clustering
- 🤖 YOLO11 model integration for visual detection
- 📊 Visualization tools with RViz markers
- ⚙️ Configurable detection parameters

---

## System Requirements

### Operating System
- **Linux** (Ubuntu 20.04 or 22.04 recommended)
- Other Linux distributions with ROS2 support

### ROS2 Distribution
- **ROS2 Humble** (recommended)
- ROS2 Iron or Rolling (also compatible)

### Software Dependencies

#### Required System Packages
```bash
# ROS2 Core
sudo apt update
sudo apt install ros-humble-desktop-full

# Build tools
sudo apt install python3-colcon-common-extensions
sudo apt install python3-rosdep python3-vcstool

# PCL and related libraries
sudo apt install libpcl-dev
sudo apt install ros-humble-pcl-conversions
sudo apt install ros-humble-pcl-ros

# Octomap
sudo apt install liboctomap-dev
sudo apt install ros-humble-octomap-msgs

# Additional utilities
sudo apt install ros-humble-ament-cmake
sudo apt install ros-humble-ament-cmake-python
```

#### Python Dependencies
```bash
# Core Python packages
pip3 install numpy
pip3 install open3d  # For PCD file handling (optional)

# YOLO/ML dependencies (for model_predict.py)
pip3 install ultralytics
pip3 install torch torchvision  # PyTorch
```

### Hardware Requirements
- **RAM**: Minimum 4GB (8GB+ recommended for processing large point clouds)
- **CPU**: Multi-core processor recommended
- **GPU**: Optional but recommended for YOLO inference

---

## Installation

### Step 1: Install ROS2

If ROS2 is not already installed:

```bash
# Add ROS2 repository
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y

curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS2 Humble
sudo apt update
sudo apt install ros-humble-desktop-full
```

### Step 2: Clone or Navigate to Workspace

```bash
# If you're setting this up for the first time
cd /home/sakar04/ros2_ws

# Or clone from repository (if applicable)
# git clone <repository-url> ros2_ws
# cd ros2_ws
```

### Step 3: Install Dependencies

```bash
# Initialize rosdep (first time only)
sudo rosdep init
rosdep update

# Install workspace dependencies
cd /home/sakar04/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

### Step 4: Install Python Dependencies

```bash
# Install Python packages
pip3 install numpy open3d ultralytics torch torchvision
```

---

## Workspace Structure

```
ros2_ws/
├── src/                          # Source packages
│   ├── mmr_wall_detection/       # Main wall detection package
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── README.md
│   │   ├── QUICKSTART.md
│   │   ├── ARCHITECTURE.md
│   │   ├── msg/                  # Custom message definitions
│   │   │   └── WallInfo.msg
│   │   ├── srv/                  # Service definitions
│   │   │   └── DetectWalls.srv
│   │   ├── src/                  # C++ and Python source files
│   │   │   ├── wall_detection_service.cpp
│   │   │   ├── test_client.py
│   │   │   ├── test_pcd_file.py
│   │   │   └── nav2_wall_detector_example.py
│   │   ├── launch/               # Launch files
│   │   │   ├── wall_detection.launch.py
│   │   │   └── nav2_wall_detection.launch.py
│   │   ├── config/               # Configuration files
│   │   └── include/              # C++ headers
│   │
│   ├── wall_segmentation/        # Wall segmentation utilities
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── src/                  # Multiple C++ utilities
│   │   │   ├── wall_segmentation_livox.cpp
│   │   │   ├── wall_segment.cpp
│   │   │   ├── detect.cpp
│   │   │   ├── reconstruct.cpp
│   │   │   └── [other utilities]
│   │   └── data/                 # Sample data files
│   │
│   ├── wall_segmentation_interfaces/  # Custom interfaces
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   └── srv/
│   │       └── SegmentWalls.srv
│   │
│   ├── model_predict.py          # YOLO inference script
│   └── yolo11n.pt                # Pre-trained YOLO model weights
│
├── build/                        # Build artifacts (generated)
├── install/                      # Installation files (generated)
├── log/                          # Build and runtime logs
└── README.md                     # This file
```

---

## Environment Setup

### ROS2 Environment

Every time you open a new terminal, you need to source the ROS2 environment:

```bash
# Source ROS2 installation
source /opt/ros/humble/setup.bash

# Source your workspace (after building)
source /home/sakar04/ros2_ws/install/setup.bash
```

### Add to ~/.bashrc (Recommended)

To automatically source ROS2 in every new terminal:

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source /home/sakar04/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### Verify Environment

```bash
# Check ROS2 installation
printenv | grep ROS

# Should show:
# ROS_VERSION=2
# ROS_DISTRO=humble
# ROS_PYTHON_VERSION=3
```

---

## Building the Workspace

### Initial Build (All Packages)

```bash
cd /home/sakar04/ros2_ws

# Build all packages
colcon build

# Source the workspace
source install/setup.bash
```

### Build Specific Package

```bash
# Build only mmr_wall_detection
colcon build --packages-select mmr_wall_detection

# Build only wall_segmentation
colcon build --packages-select wall_segmentation

# Build with dependencies
colcon build --packages-up-to mmr_wall_detection
```

### Build Options

```bash
# Build with verbose output
colcon build --event-handlers console_direct+

# Build with debugging symbols
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Debug

# Clean build (start fresh)
rm -rf build/ install/ log/
colcon build
```

### After Building

Always source the workspace after building:

```bash
source install/setup.bash

# Or use this shorthand
. install/setup.bash
```

---

## Package Details

### 1. mmr_wall_detection

**Description**: Main ROS2 service package for detecting walls from sensor data.

**Key Features**:
- Accepts PointCloud2 or OccupancyGrid inputs
- PCL-based wall segmentation
- Returns individual wall segments with metadata
- Nav2 compatible

**Services**:
- `/detect_walls` (mmr_wall_detection/srv/DetectWalls)

**Nodes**:
- `wall_detection_service` - Main detection service
- `nav2_wall_detector_example` - Nav2 integration example

**Parameters**:
- `voxel_leaf_size` (default: 0.05) - Voxel grid downsampling
- `normal_radius_search` (default: 0.2) - Normal estimation radius
- `vertical_threshold` (default: 0.8) - Wall verticality threshold
- `smoothness_threshold` (default: 20.0) - Surface smoothness
- `min_cluster_size` (default: 250) - Minimum points per wall

**Documentation**: See [src/mmr_wall_detection/README.md](src/mmr_wall_detection/README.md)

---

### 2. wall_segmentation

**Description**: Collection of PCL-based utilities for wall segmentation and reconstruction.

**Executables**:
- `compute_normals` - Compute point cloud normals
- `compute_euclid` - Euclidean clustering
- `wall_segment` - Wall segmentation
- `detect` - Wall detection from point clouds
- `reconstruct` - Wall reconstruction
- `uuid_seq` - UUID sequencing for walls
- `extract_wall` - Extract individual walls

**Usage**: Standalone utilities for offline processing

---

### 3. wall_segmentation_interfaces

**Description**: Custom ROS2 service definitions.

**Services**:
- `SegmentWalls.srv` - Wall segmentation service interface

---

### 4. model_predict.py (Standalone)

**Description**: YOLO11-based wall detection from camera/video.

**Features**:
- Real-time inference from webcam or video
- Uses pre-trained YOLO11n model
- Saves and displays results

---

## Usage Guide

### 🚀 Quick Start

#### 1. Launch Wall Detection Service

```bash
# Terminal 1: Start the service
cd /home/sakar04/ros2_ws
source install/setup.bash
ros2 launch mmr_wall_detection wall_detection.launch.py
```

#### 2. Test with Sample Service Call

```bash
# Terminal 2: Call the service
source install/setup.bash
ros2 service call /detect_walls mmr_wall_detection/srv/DetectWalls "{use_pointcloud: true}"
```

---

### 📡 Using with Point Cloud Data

#### Option A: With Real Sensor (LiDAR/RGB-D Camera)

```bash
# Terminal 1: Launch your sensor driver
ros2 launch <your_sensor_package> <sensor_launch_file>

# Terminal 2: Launch wall detection with Nav2 integration
ros2 launch mmr_wall_detection nav2_wall_detection.launch.py pointcloud_topic:=/your/pointcloud/topic

# Terminal 3: Visualize in RViz
ros2 run rviz2 rviz2
```

In RViz, add:
- **MarkerArray** display for `/wall_markers`
- **PointCloud2** display for `/wall_clouds`

#### Option B: With PCD File

```bash
# Terminal 1: Launch service
ros2 launch mmr_wall_detection wall_detection.launch.py

# Terminal 2: Test with PCD file
cd /home/sakar04/ros2_ws
source install/setup.bash
ros2 run mmr_wall_detection test_pcd_file /path/to/your/file.pcd
```

---

### 🎥 Using YOLO Model for Visual Detection

```bash
cd /home/sakar04/ros2_ws/src
python3 model_predict.py

# For specific video file
# Edit model_predict.py and change source=0 to source='video.mp4'
```

---

### 🔧 Using Wall Segmentation Utilities

These are standalone C++ utilities for offline processing:

```bash
# Compute normals from point cloud
ros2 run wall_segmentation compute_normals input.pcd output.pcd

# Segment walls
ros2 run wall_segmentation wall_segment input.pcd output.pcd

# Detect walls
ros2 run wall_segmentation detect input.pcd
```

---

### 📊 Monitoring and Debugging

```bash
# List all running nodes
ros2 node list

# List all services
ros2 service list

# Check service type
ros2 service type /detect_walls

# Monitor topics
ros2 topic list
ros2 topic echo /wall_markers

# Check node info
ros2 node info /wall_detection_service

# View computational graph
rqt_graph
```

---

## Testing

### Test Wall Detection Service

```bash
# Terminal 1: Launch service
ros2 launch mmr_wall_detection wall_detection.launch.py

# Terminal 2: Run test client
ros2 run mmr_wall_detection test_client
```

### Test with Custom Parameters

```bash
ros2 launch mmr_wall_detection wall_detection.launch.py \
    voxel_leaf_size:=0.03 \
    normal_radius_search:=0.15 \
    min_cluster_size:=300
```

### Verify Build

```bash
# Check if executables are installed
ls install/mmr_wall_detection/lib/mmr_wall_detection/

# Check if Python scripts are installed
ls install/mmr_wall_detection/lib/python3.10/site-packages/mmr_wall_detection/
```

---

## Troubleshooting

### Common Issues

#### 1. **"Package not found" errors during build**

```bash
# Install missing dependencies
rosdep install --from-paths src --ignore-src -r -y

# Specifically for PCL
sudo apt install libpcl-dev ros-humble-pcl-conversions
```

#### 2. **"No such file or directory" when sourcing**

```bash
# Make sure you've built the workspace first
cd /home/sakar04/ros2_ws
colcon build
source install/setup.bash
```

#### 3. **Python import errors**

```bash
# Install Python dependencies
pip3 install numpy open3d ultralytics

# Make sure ROS2 Python packages are installed
sudo apt install python3-rclpy ros-humble-example-interfaces
```

#### 4. **CMake errors during build**

```bash
# Clear build artifacts and rebuild
cd /home/sakar04/ros2_ws
rm -rf build/ install/ log/
colcon build --cmake-clean-cache
```

#### 5. **Service not found**

```bash
# Check if service is running
ros2 service list | grep detect_walls

# Restart the service node
ros2 launch mmr_wall_detection wall_detection.launch.py
```

#### 6. **YOLO model errors**

```bash
# Ensure model weights exist
ls /home/sakar04/ros2_ws/src/yolo11n.pt

# Reinstall ultralytics
pip3 install --upgrade ultralytics
```

### Debug Build Issues

```bash
# Verbose build output
colcon build --event-handlers console_direct+

# Build single package with verbose
colcon build --packages-select mmr_wall_detection --event-handlers console_direct+

# Check for missing dependencies
rosdep check --from-paths src --ignore-src
```

### Check Logs

```bash
# View build logs
cat log/latest_build/events.log

# View runtime logs
ros2 run <package> <node> --ros-args --log-level debug
```

---

## Additional Resources

### Documentation Files

- [mmr_wall_detection/README.md](src/mmr_wall_detection/README.md) - Detailed package documentation
- [mmr_wall_detection/QUICKSTART.md](src/mmr_wall_detection/QUICKSTART.md) - Quick start guide
- [mmr_wall_detection/ARCHITECTURE.md](src/mmr_wall_detection/ARCHITECTURE.md) - Architecture overview

### Useful Commands Cheat Sheet

```bash
# === Build Commands ===
colcon build                                    # Build all packages
colcon build --packages-select <package>        # Build specific package
colcon build --packages-up-to <package>         # Build with dependencies

# === Environment ===
source /opt/ros/humble/setup.bash               # Source ROS2
source install/setup.bash                       # Source workspace

# === Running ===
ros2 launch <package> <launch_file>             # Launch file
ros2 run <package> <executable>                 # Run executable

# === Inspection ===
ros2 node list                                  # List nodes
ros2 topic list                                 # List topics
ros2 service list                               # List services
ros2 interface show <interface>                 # Show interface definition

# === Debugging ===
ros2 topic echo <topic>                         # Monitor topic
ros2 node info <node>                           # Node information
ros2 run rqt_graph rqt_graph                    # Visualize graph
```

### External Links

- [ROS2 Documentation](https://docs.ros.org/en/humble/)
- [PCL Tutorials](https://pointclouds.org/documentation/tutorials/)
- [Nav2 Documentation](https://navigation.ros.org/)
- [YOLO Documentation](https://docs.ultralytics.com/)

---

## Workflow for New Team Members

### Day 1: Setup

1. **Install ROS2** following [Installation](#installation)
2. **Clone/Navigate** to workspace
3. **Install dependencies**: `rosdep install --from-paths src --ignore-src -r -y`
4. **Build workspace**: `colcon build`
5. **Source environment**: `source install/setup.bash`

### Day 2: Familiarization

1. **Read package READMEs** in `src/mmr_wall_detection/`
2. **Launch service**: `ros2 launch mmr_wall_detection wall_detection.launch.py`
3. **Run test client**: `ros2 run mmr_wall_detection test_client`
4. **Experiment with parameters**

### Day 3: Development

1. **Modify code** in `src/` directory
2. **Rebuild**: `colcon build --packages-select <package>`
3. **Test changes**
4. **Use `git` for version control**

---

## Contributing

When contributing to this workspace:

1. Create a new branch for your feature
2. Make changes in the `src/` directory
3. Build and test thoroughly
4. Update relevant documentation
5. Submit for review

---

## Maintainer

**Name**: sakar04  
**Email**: prajwal@sakarrobotics.com

---

## License

Apache-2.0 (see individual package.xml files)

---

**Last Updated**: January 19, 2026

---

## Quick Reference Card

```bash
# === SETUP (First Time) ===
source /opt/ros/humble/setup.bash
cd /home/sakar04/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash

# === DAILY USE ===
cd /home/sakar04/ros2_ws
source install/setup.bash
ros2 launch mmr_wall_detection wall_detection.launch.py

# === AFTER CODE CHANGES ===
colcon build --packages-select <modified_package>
source install/setup.bash
```
