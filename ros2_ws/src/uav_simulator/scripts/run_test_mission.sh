#!/bin/bash
# Launcher for VLM Vision Mission Test
# Ensures ROS 2 Humble (Python 3.10) is used instead of Conda

# Resolve the actual script directory
REAL_SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(dirname "$REAL_SCRIPT_PATH")

# Find Project Root (uav_sim/) by looking for PX4-Autopilot upwards
PROJECT_DIR=""
CUR_DIR="$SCRIPT_DIR"
while [ "$CUR_DIR" != "/" ]; do
    if [ -d "$CUR_DIR/PX4-Autopilot" ]; then
        PROJECT_DIR="$CUR_DIR"
        break
    fi
    CUR_DIR=$(dirname "$CUR_DIR")
done

if [ -z "$PROJECT_DIR" ]; then
    echo "Error: Could not find Project Root (uav_sim/) containing PX4-Autopilot."
    exit 1
fi

echo "========================================"
echo "VLM Vision Mission Launcher"
echo "========================================"

# Clean environment and source ROS 2
unset PYTHONPATH
# We use a subshell to source and run so we don't pollute the current shell if needed,
# but here it's fine.
source /opt/ros/humble/setup.bash

# Use system python3
SYSTEM_PYTHON="/usr/bin/python3"
# We don't use PYTHONNOUSERSITE because mavsdk is in ~/.local

# Start ROS-Gazebo Bridge if not publishing
# ros_gz_bridge does NOT support Image; use ros_gz_image for camera image.
if ! ros2 topic info /camera/down/image_raw 2>/dev/null | grep -q "Publisher count: [1-9]"; then
    echo "Starting ROS-Gazebo Bridge..."
    pkill -f "ros_gz_bridge" || true
    pkill -f "ros_gz_image" || true
    export GZ_IP="${GZ_IP:-127.0.0.1}"
    ros2 run ros_gz_image image_bridge /camera/down/image_raw > /dev/null 2>&1 &
    ros2 run ros_gz_image image_bridge /model/x500_vlm_0/camera/down/image_raw /camera/down/image_raw > /dev/null 2>&1 &
    ros2 run ros_gz_bridge parameter_bridge \
        /camera/down/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
        > /dev/null 2>&1 &
    trap "pkill -f ros_gz_image; pkill -f ros_gz_bridge" EXIT
    sleep 3
fi

echo "Using Python: $($SYSTEM_PYTHON --version)"
echo "Starting mission..."
echo ""

$SYSTEM_PYTHON "$SCRIPT_DIR/test_mission.py"
