# Quick Start Guide

## Prerequisites Check

```bash
# Check ROS2 installation
ros2 --version

# Check Python version
python3 --version

# Check CUDA availability
python3 -c "import torch; print(f'CUDA available: {torch.cuda.is_available()}')"

# Check cameras
rs-enumerate-devices
```

## Installation (5 minutes)

```bash
# Run installation script
./install.sh

# Or manual installation
pip3 install -r requirements.txt
cd ~/ros2_ws
colcon build --packages-select triple_depth2object_position
source install/setup.bash
```

## Calibration (10 minutes)

### 1. Generate Calibration Board
```bash
python3 scripts/generate_charuco_board_pdf.py
# Print the PDF on A3 paper
```

### 2. Stereo Calibration
```bash
ros2 launch triple_depth2object_position charuco_calibration.launch.py mode:=stereo
```
- Show board to both cameras
- Press SPACE to capture (50+ samples)
- Press 'c' to calibrate
- Press 's' to save
- Press ESC to exit

### 3. Base Calibration
```bash
# Place board at known position relative to robot base
ros2 launch triple_depth2object_position charuco_calibration.launch.py mode:=base \
  board_x:=0.5 board_y:=0.0 board_z:=0.15
```

## Running Object Detection (2 minutes)

### Terminal 1: Launch System
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch triple_depth2object_position object_detection.launch.py
```

### Terminal 2: Send Query
```bash
source ~/ros2_ws/install/setup.bash
ros2 topic pub /object_query std_msgs/String "data: '[\"bottle\", \"can\"]'" --once
```

### Terminal 3: View Results
```bash
source ~/ros2_ws/install/setup.bash
ros2 topic echo /object_detection_result
```

## Visualization

```bash
# Launch RViz
ros2 launch triple_depth2object_position visualization.launch.py
```

## Socket Interface (For External Apps)

### Start Socket Server
```bash
python3 scripts/object_detection_socket_server.py
```

### Test with Client
```bash
python3 examples/example_socket_client.py
```

## Common Issues & Solutions

### Cameras Not Found
```bash
# Check USB connections
lsusb | grep Intel

# Reset USB
sudo modprobe -r uvcvideo
sudo modprobe uvcvideo
```

### CUDA Out of Memory
```bash
# Reduce batch size in config
vim config/object_detection_config.yaml
# Set: batch_size: 1
```

### Import Errors
```bash
# Rebuild with symlink
colcon build --packages-select triple_depth2object_position --symlink-install
source install/setup.bash
```

## Verify Installation

```bash
# Check package
ros2 pkg list | grep triple_depth2object_position

# List available launch files
ros2 launch triple_depth2object_position <TAB><TAB>

# Check topics
ros2 topic list | grep camera
```

## Next Steps

1. Read full [README.md](README.md) for detailed documentation
2. Explore [examples/](examples/) directory
3. Adjust [config/](config/) files for your setup
4. Join discussions on GitHub Issues