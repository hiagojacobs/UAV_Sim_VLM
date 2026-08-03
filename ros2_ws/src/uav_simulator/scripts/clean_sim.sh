#!/bin/bash
# VLM simulation cleanup script
# Forces termination of all related processes and cleans temporary files

echo "Cleaning up VLM simulation processes..."

# Kill PX4 and related processes
echo "- Stopping PX4..."
pkill -9 -f px4 || true

# Kill Gazebo (GZ) processes
echo "- Stopping Gazebo..."
pkill -9 -f gz || true
pkill -9 -f "gz sim" || true
pkill -9 -f gazebo || true

# Kill RViz
echo "- Stopping RViz..."
pkill -9 -f rviz2 || true
pkill -9 -f rviz || true

# Kill MAVSDK
echo "- Stopping MAVSDK..."
pkill -9 -f mavsdk_server || true

# Kill ROS2 bridges and MAVROS
echo "- Stopping ROS2 Bridges and MAVROS..."
pkill -9 -f image_bridge || true
pkill -9 -f ros_gz_bridge || true
pkill -9 -f ros_gz_image || true
pkill -9 -f mavros_node || true
pkill -9 -f rclpy || true

# Kill common python test scripts
echo "- Stopping Python test scripts..."
pkill -f apply_params.py || true
pkill -f test_takeoff_land.py || true
pkill -f move_cone.py || true
pkill -f mission_manager_node.py || true
pkill -f navigation_node.py || true
pkill -f qr_reader_node.py || true
pkill -f obstacle_detector_node.py || true

# Clean up temporary directories
echo "- Cleaning /tmp/px4* and /tmp/gz*..."
rm -rf /tmp/px4*
rm -rf /tmp/gz*

echo "✓ Cleanup complete."
