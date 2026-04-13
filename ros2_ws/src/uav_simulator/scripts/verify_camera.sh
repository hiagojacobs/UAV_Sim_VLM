#!/bin/bash
# Verify camera bridge: Gazebo topics, ROS publishers, and how to fix.
# Run this while the simulation is running (Gazebo + PX4 + drone visible).

set -e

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

PKG_DIR="$(dirname "$SCRIPT_DIR")"

echo "=========================================="
echo "VLM Camera Bridge Verification"
echo "=========================================="

# Source ROS
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
elif [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
else
    echo "ROS 2 not found. Install and source (e.g. source /opt/ros/humble/setup.bash)"
    exit 1
fi

echo ""
echo "1. ROS topic /camera/down/image_raw"
if ros2 topic list | grep -q "/camera/down/image_raw"; then
    ros2 topic info /camera/down/image_raw --verbose 2>/dev/null || ros2 topic info /camera/down/image_raw
    PUB_COUNT=$(ros2 topic info /camera/down/image_raw 2>/dev/null | grep "Publisher count" || true)
    if echo "$PUB_COUNT" | grep -q "Publisher count: 0"; then
        echo "   -> No publisher. Bridge or Gazebo may not be running."
    else
        echo "   -> OK (publisher present). Check rate: ros2 topic hz /camera/down/image_raw"
    fi
else
    echo "   -> Topic does not exist. Start the bridge (see below)."
fi

echo ""
echo "2. Gazebo topics (if gz in PATH and sim running)"
if command -v gz &>/dev/null; then
    GZ_TOPICS=$(gz topic -l 2>/dev/null | grep -i image || true)
    if [ -n "$GZ_TOPICS" ]; then
        echo "$GZ_TOPICS" | while read -r t; do echo "   $t"; done
        echo "   -> Use one of these as GZ_TOPIC when starting the bridge manually."
    else
        echo "   -> No image topics in Gazebo (or gz topic -l failed). Is the sim running with x500_vlm?"
    fi
else
    echo "   -> gz not in PATH. Install Gazebo Sim and run: gz topic -l | grep -i image"
fi

echo ""
echo "3. Bridge logs (last 20 lines)"
if [ -f /tmp/vlm_bridge.log ]; then
    echo "   --- /tmp/vlm_bridge.log (parameter_bridge) ---"
    tail -20 /tmp/vlm_bridge.log
else
    echo "   -> No /tmp/vlm_bridge.log"
fi
if [ -f /tmp/vlm_image_bridge.log ]; then
    echo "   --- /tmp/vlm_image_bridge.log (image_bridge) ---"
    tail -20 /tmp/vlm_image_bridge.log
else
    echo "   -> No /tmp/vlm_image_bridge.log"
fi

echo ""
echo "4. Start bridge manually (if no ROS publisher)"
echo "   Con la sim EN MARCHA, en otra terminal:"
echo "   $PKG_DIR/scripts/start_camera_bridge_manual.sh"
echo "   (Descubre topics gz y arranca el bridge con el topic correcto.)"
echo ""
echo "5. Full launch (if bridge never started)"
echo "   $PKG_DIR/scripts/launch_vlm.sh x500_vlm"
echo "=========================================="
