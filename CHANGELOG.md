# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.0.0] - 2024-12-16

### Added
- Initial release of Triple Depth2Object Position package
- Dual Intel RealSense D435 camera support
- Stereo camera calibration using ChArUco boards
- Camera-to-base frame calibration
- 3D object detection using GroundingDINO AI model
- Real-time 3D position estimation in base frame
- Point cloud fusion from multiple cameras
- TCP socket interface for external applications
- RViz visualization for cameras, objects, and point clouds
- Comprehensive launch files for different operation modes
- Example scripts for ROS2 and socket communication
- Installation script for Ubuntu 20.04/22.04
- Support for NVIDIA Jetson Orin platform

### Features
- **Calibration System**
  - Stereo calibration for camera-to-camera transformation
  - Base calibration for camera-to-robot transformation
  - ChArUco board detection and pose estimation
  - Calibration data persistence in YAML format

- **Object Detection**
  - AI-powered object detection using GroundingDINO
  - Natural language object queries
  - Multi-camera detection fusion
  - Confidence-weighted position averaging
  - JSON-formatted results

- **3D Mapping**
  - Point cloud generation from depth cameras
  - Multi-camera point cloud merging
  - Coordinate transformation to base frame
  - Real-time visualization in RViz

- **Communication**
  - ROS2 topic interface
  - TCP socket server for external applications
  - JSON message format
  - Asynchronous query processing

### Technical Specifications
- ROS2 Humble compatibility
- Python 3.8+ support
- CUDA acceleration for AI inference
- OpenCV 4.7.0 with ArUco support
- PyTorch 1.13+ with CUDA support

### Known Issues
- Detection processing time ~2-3 seconds per query
- Requires minimum 4GB GPU memory for GroundingDINO
- Camera serial numbers hardcoded in launch files

### Hardware Requirements
- 2x Intel RealSense D435 cameras
- NVIDIA GPU with CUDA 11.4+ support
- USB 3.0 ports for cameras
- Minimum 8GB RAM (16GB recommended)

## [Unreleased]

### Planned Features
- Support for additional camera models
- Integration with more AI models (YOLO, SAM, etc.)
- Web-based monitoring interface
- Automated calibration procedures
- Docker container support
- Multi-robot coordination
- Cloud-based model updates

### Improvements
- Performance optimization for edge devices
- Reduced detection latency
- Dynamic camera configuration
- Extended unit test coverage
- CI/CD pipeline integration