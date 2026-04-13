#!/usr/bin/env python3
"""
Petrobras Robotics Challenge - HITL (Hardware In The Loop) Launcher

Gazebo provides simulated cameras and arena.
PX4 runs on the REAL Pixhawk connected via USB/serial.
Motors spin for real -- REMOVE PROPELLERS before testing!

Usage:
  # Default (Pixhawk on /dev/ttyACM0, phase 1):
  ros2 launch petrobras_mission petrobras_hitl.launch.py

  # Custom serial port, phase 2:
  ros2 launch petrobras_mission petrobras_hitl.launch.py \
      fcu_url:=/dev/ttyUSB0:921600 phase:=2

Prerequisites:
  1. Set SYS_HITL=1 in PX4 parameters (via QGroundControl)
  2. Connect Pixhawk via USB
  3. REMOVE ALL PROPELLERS
  4. Launch Gazebo with the Petrobras arena separately
"""

import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _clear_log(context):
    pkg = get_package_share_directory('petrobras_mission')
    scripts = os.path.join(os.path.dirname(pkg), '..', 'src', 'petrobras_mission', 'scripts')
    sys.path.insert(0, os.path.abspath(scripts))
    try:
        from node_logger import clear_mission_log
        clear_mission_log()
    except Exception:
        log_dir = os.path.expanduser('~/petrobras_logs')
        os.makedirs(log_dir, exist_ok=True)
        with open(os.path.join(log_dir, 'mission.log'), 'w') as f:
            f.write('=== Petrobras mission log cleared ===\n')
    return []


def generate_launch_description():
    # Arguments
    fcu_url_arg = DeclareLaunchArgument(
        'fcu_url', default_value='/dev/ttyACM0:921600',
        description='MAVROS FCU URL for real Pixhawk (serial)')
    phase_arg = DeclareLaunchArgument(
        'phase', default_value='1',
        description='Active phase (1-4)')
    camera_topic_arg = DeclareLaunchArgument(
        'camera_topic', default_value='/camera/down/image_raw',
        description='Gazebo simulated downward camera topic')
    use_mavros_arg = DeclareLaunchArgument(
        'use_mavros', default_value='true',
        description='Whether to use MAVROS services')

    # Config
    pkg_share = get_package_share_directory('petrobras_mission')
    hitl_config = os.path.join(pkg_share, 'config', 'petrobras_params_hitl.yaml')

    # MAVROS -- connects to REAL Pixhawk via USB serial
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[hitl_config, {
            'fcu_url': LaunchConfiguration('fcu_url'),
            'gcs_url': '',
            'target_system_id': 1,
            'target_component_id': 1,
            'fcu_protocol': 'v2.0',
            'use_sim_time': False,
        }])

    # VIO Bridge (Gazebo odometry -> MAVROS vision_pose)
    vio_bridge_node = Node(
        package='petrobras_mission',
        executable='vio_bridge.py',
        name='vio_bridge',
        output='screen',
        parameters=[hitl_config, {'mavros_namespace': '/mavros'}])

    # Arena Vision (Gazebo cameras)
    arena_vision_node = Node(
        package='petrobras_mission',
        executable='arena_vision.py',
        name='arena_vision',
        output='screen',
        parameters=[hitl_config, {
            'camera_topic': LaunchConfiguration('camera_topic')}])

    # Display Reader (Gazebo cameras)
    display_reader_node = Node(
        package='petrobras_mission',
        executable='display_reader.py',
        name='display_reader',
        output='screen',
        parameters=[hitl_config, {
            'camera_topic': LaunchConfiguration('camera_topic')}])

    # Package Handler (Gazebo cameras)
    package_handler_node = Node(
        package='petrobras_mission',
        executable='package_handler.py',
        name='package_handler',
        output='screen',
        parameters=[hitl_config, {
            'camera_topic': LaunchConfiguration('camera_topic')}])

    # Base Mapper
    base_mapper_node = Node(
        package='petrobras_mission',
        executable='base_mapper.py',
        name='base_mapper',
        output='screen',
        parameters=[hitl_config])

    # Navigation (delayed for MAVROS + Pixhawk connection)
    nav_node = Node(
        package='petrobras_mission',
        executable='petrobras_nav.py',
        name='petrobras_nav',
        output='screen',
        parameters=[hitl_config])

    # Mission Manager (delayed)
    manager_node = Node(
        package='petrobras_mission',
        executable='petrobras_manager.py',
        name='petrobras_manager',
        output='screen',
        parameters=[hitl_config, {
            'use_mavros': LaunchConfiguration('use_mavros'),
            'active_phase': LaunchConfiguration('phase'),
        }])

    return LaunchDescription([
        OpaqueFunction(function=_clear_log),
        fcu_url_arg,
        phase_arg,
        camera_topic_arg,
        use_mavros_arg,
        mavros_node,
        vio_bridge_node,
        arena_vision_node,
        base_mapper_node,
        display_reader_node,
        package_handler_node,
        TimerAction(
            period=8.0,
            actions=[nav_node, manager_node])
    ])
