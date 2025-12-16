#!/bin/bash

# Triple Depth2Object Position Installation Script
# For ROS2 Humble on Ubuntu 20.04/22.04

set -e  # Exit on error

echo "=========================================="
echo "Triple Depth2Object Position Installation"
echo "=========================================="

# Color codes for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Function to print colored messages
print_success() {
    echo -e "${GREEN}✓ $1${NC}"
}

print_error() {
    echo -e "${RED}✗ $1${NC}"
}

print_info() {
    echo -e "${YELLOW}→ $1${NC}"
}

# Check if running on Ubuntu
if ! command -v lsb_release &> /dev/null; then
    print_error "This script requires Ubuntu 20.04 or 22.04"
    exit 1
fi

UBUNTU_VERSION=$(lsb_release -rs)
if [[ "$UBUNTU_VERSION" != "20.04" && "$UBUNTU_VERSION" != "22.04" ]]; then
    print_error "This script requires Ubuntu 20.04 or 22.04 (detected: $UBUNTU_VERSION)"
    exit 1
fi

# Check if ROS2 Humble is installed
if [ ! -d "/opt/ros/humble" ]; then
    print_error "ROS2 Humble is not installed. Please install it first."
    echo "Visit: https://docs.ros.org/en/humble/Installation.html"
    exit 1
fi

print_success "ROS2 Humble detected"

# Source ROS2
source /opt/ros/humble/setup.bash

# Update package list
print_info "Updating package list..."
sudo apt update

# Install system dependencies
print_info "Installing system dependencies..."
sudo apt install -y \
    python3-pip \
    python3-opencv \
    python3-numpy \
    python3-yaml \
    git \
    wget \
    curl \
    build-essential \
    cmake

# Install ROS2 dependencies
print_info "Installing ROS2 dependencies..."
sudo apt install -y \
    ros-humble-realsense2-camera \
    ros-humble-realsense2-description \
    ros-humble-cv-bridge \
    ros-humble-message-filters \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-rviz2 \
    ros-humble-rqt*

print_success "ROS2 dependencies installed"

# Install Python dependencies
print_info "Installing Python dependencies..."
pip3 install --upgrade pip
pip3 install -r requirements.txt

# Special handling for PyTorch on Jetson
if [ -f /etc/nv_tegra_release ]; then
    print_info "Jetson platform detected. Installing PyTorch for Jetson..."
    # Check CUDA version and install appropriate PyTorch
    if command -v nvcc &> /dev/null; then
        CUDA_VERSION=$(nvcc --version | grep release | awk '{print $6}' | cut -d',' -f1)
        print_info "CUDA version: $CUDA_VERSION"

        # Install PyTorch for Jetson (adjust URL based on JetPack version)
        pip3 install --no-cache-dir torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu118
    else
        print_error "CUDA not found on Jetson. Please install JetPack."
        exit 1
    fi
else
    # Regular Ubuntu installation
    if command -v nvidia-smi &> /dev/null; then
        print_info "NVIDIA GPU detected. Installing PyTorch with CUDA support..."
        pip3 install torch torchvision --index-url https://download.pytorch.org/whl/cu118
    else
        print_info "No NVIDIA GPU detected. Installing CPU-only PyTorch..."
        pip3 install torch torchvision
    fi
fi

print_success "Python dependencies installed"

# Create necessary directories
print_info "Creating necessary directories..."
mkdir -p ~/ros2_ws/calibration_data
mkdir -p /tmp/groundingdino_models

# Download GroundingDINO model if not exists
if [ ! -f /opt/models/groundingdino/groundingdino_swint_ogc.pth ]; then
    print_info "Downloading GroundingDINO model..."
    sudo mkdir -p /opt/models/groundingdino/

    # Download model weights
    sudo wget -q --show-progress \
        https://github.com/IDEA-Research/GroundingDINO/releases/download/v0.1.0-alpha/groundingdino_swint_ogc.pth \
        -O /opt/models/groundingdino/groundingdino_swint_ogc.pth

    # Download config file
    sudo wget -q --show-progress \
        https://raw.githubusercontent.com/IDEA-Research/GroundingDINO/main/groundingdino/config/GroundingDINO_SwinT_OGC.py \
        -O /opt/models/groundingdino/GroundingDINO_SwinT_OGC.py

    print_success "GroundingDINO model downloaded"
else
    print_success "GroundingDINO model already exists"
fi

# Verify camera connection
print_info "Checking for Intel RealSense cameras..."
if command -v rs-enumerate-devices &> /dev/null; then
    CAMERA_COUNT=$(rs-enumerate-devices | grep -c "Serial Number" || true)
    if [ "$CAMERA_COUNT" -ge 2 ]; then
        print_success "Found $CAMERA_COUNT RealSense cameras"
        rs-enumerate-devices | grep "Serial Number"
    elif [ "$CAMERA_COUNT" -eq 1 ]; then
        print_info "Found only 1 RealSense camera. This package requires 2 cameras for stereo operation."
    else
        print_info "No RealSense cameras detected. Please connect the cameras."
    fi
else
    print_error "RealSense SDK not installed. Installing..."
    # Install Intel RealSense SDK
    sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE
    sudo add-apt-repository "deb https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" -u
    sudo apt install -y librealsense2-dkms librealsense2-utils librealsense2-dev
fi

# Build the ROS2 package
print_info "Building ROS2 package..."
cd ~/ros2_ws

# Clean previous builds if exist
rm -rf build/triple_depth2object_position install/triple_depth2object_position

# Build
colcon build --packages-select triple_depth2object_position --symlink-install

if [ $? -eq 0 ]; then
    print_success "Package built successfully"
else
    print_error "Package build failed"
    exit 1
fi

# Source the package
source install/setup.bash

# Verify installation
print_info "Verifying installation..."

# Check if Python can import the package
python3 -c "import dual_camera_system" 2>/dev/null
if [ $? -eq 0 ]; then
    print_success "Python package imported successfully"
else
    print_error "Failed to import Python package"
fi

# Check if ROS2 can find the package
if ros2 pkg list | grep -q triple_depth2object_position; then
    print_success "ROS2 package found"
else
    print_error "ROS2 package not found"
fi

# Test CUDA availability
print_info "Checking CUDA availability..."
python3 -c "import torch; print(f'PyTorch CUDA available: {torch.cuda.is_available()}')"
if [ $? -eq 0 ]; then
    python3 -c "import torch; print(f'CUDA device count: {torch.cuda.device_count()}')" 2>/dev/null || true
    python3 -c "import torch; print(f'CUDA device name: {torch.cuda.get_device_name(0) if torch.cuda.is_available() else \"N/A\"}')" 2>/dev/null || true
fi

# Create desktop shortcut for easy launch (optional)
print_info "Creating desktop shortcuts..."
cat > ~/Desktop/triple_depth2object.desktop << EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=Triple Depth2Object Position
Comment=Launch 3D object detection system
Exec=gnome-terminal -- bash -c "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && ros2 launch triple_depth2object_position object_detection.launch.py; exec bash"
Icon=applications-science
Terminal=true
Categories=Development;Science;
EOF
chmod +x ~/Desktop/triple_depth2object.desktop 2>/dev/null || true

# Print summary
echo ""
echo "=========================================="
echo "         Installation Complete!"
echo "=========================================="
echo ""
echo "Next steps:"
echo "1. Generate calibration board:"
echo "   python3 ~/ros2_ws/src/triple_depth2object_position/scripts/generate_charuco_board_pdf.py"
echo ""
echo "2. Perform stereo calibration:"
echo "   ros2 launch triple_depth2object_position charuco_calibration.launch.py mode:=stereo"
echo ""
echo "3. Perform base calibration:"
echo "   ros2 launch triple_depth2object_position charuco_calibration.launch.py mode:=base board_x:=X board_y:=Y board_z:=Z"
echo ""
echo "4. Run object detection:"
echo "   ros2 launch triple_depth2object_position object_detection.launch.py"
echo ""
echo "Remember to source the workspace in each new terminal:"
echo "   source ~/ros2_ws/install/setup.bash"
echo ""
print_success "Installation completed successfully!"