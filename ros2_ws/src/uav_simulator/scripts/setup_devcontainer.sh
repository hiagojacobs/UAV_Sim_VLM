#!/bin/bash
set -e

echo "Devcontainer Setup: Starting..."

# 0. Runtime dir for Qt/Gazebo (avoids "XDG_RUNTIME_DIR not set" and EGL in container)
mkdir -p /tmp/runtime-vscode
chmod 700 /tmp/runtime-vscode 2>/dev/null || true

# 1. Update system deps
sudo apt-get update

# 2. Update rosdep
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi
rosdep update

# 3. Install pip requirements
echo "Installing Python requirements..."
cd /workspace
pip3 install -r requirements.txt

# 4. Build ROS 2 Workspace
if [ -d "ros2_ws" ]; then
    echo "Building ROS 2 Workspace..."
    cd ros2_ws
    # Remove stale build artifacts from host path so CMake uses container path (/workspace)
    rm -rf build install log
    # Source ROS 2 before building
    source /opt/ros/humble/setup.bash
    colcon build --symlink-install
    
    # Add sourcing to bashrc
    if ! grep -q "ros2_ws/install/setup.bash" ~/.bashrc; then
        echo "source /workspace/ros2_ws/install/setup.bash" >> ~/.bashrc
    fi
else
    echo "Warning: ros2_ws directory not found."
fi

# 5. Clean PX4-Autopilot build (stale cache from host path)
if [ -d "PX4-Autopilot/build" ]; then
    echo "Cleaning PX4-Autopilot build for container path..."
    rm -rf PX4-Autopilot/build
fi

echo "Devcontainer Setup: Complete!"
