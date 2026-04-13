#!/bin/bash
# VLM Bridge Diagnostics
echo "Checking ROS 2 Topics..."
ros2 topic list | grep -E "odometry|image_raw"

echo -e "\nChecking Gazebo Topics..."
gz topic -l | grep -E "odometry|image"

echo -e "\nChecking Gazebo Odometry Info..."
ODOM_TOPIC=$(gz topic -l | grep "x500_vlm_0/odometry" | head -n 1)
if [ -n "$ODOM_TOPIC" ]; then
    gz topic -i -t "$ODOM_TOPIC"
else
    echo "ERROR: No odometry topic found in Gazebo"
fi

echo -e "\nTesting ROS 2 Odometry Reception (3s)..."
timeout 3s ros2 topic echo /model/x500_vlm_0/odometry -n 1 || echo "TIMEOUT: No ROS2 odometry received"

echo -e "\nTesting ROS 2 Camera Reception (3s)..."
timeout 3s ros2 topic echo /camera/down/image_raw -n 1 --field header || echo "TIMEOUT: No ROS2 camera images received"
