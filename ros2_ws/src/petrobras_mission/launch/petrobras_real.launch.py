#!/usr/bin/env python3
"""
Petrobras Robotics Challenge - REAL DRONE Launcher
Hardware: ZED Mini (VIO + Forward Camera) + Webcam (Downward) + MAVROS FCU.

Usage:
  # Default (Pixhawk on /dev/ttyACM0, phase 1):
  ros2 launch petrobras_mission petrobras_real.launch.py

  # Custom serial port, phase 3:
  ros2 launch petrobras_mission petrobras_real.launch.py \
      fcu_url:=/dev/ttyUSB0:921600 phase:=3

  # Custom webcam device:
  ros2 launch petrobras_mission petrobras_real.launch.py \
      down_cam_device:=/dev/video2

Prerequisites:
  1. Connect Pixhawk via USB/serial
  2. Launch ZED Mini node (zed_wrapper) separately or ensure it is running
  3. Ensure downward webcam is connected
  4. Measure arena positions and update petrobras_params_real.yaml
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
        description='MAVROS FCU URL (Serial port)')
    phase_arg = DeclareLaunchArgument(
        'phase', default_value='1',
        description='Active phase (1-4)')
    down_cam_topic_arg = DeclareLaunchArgument(
        'down_cam_topic', default_value='/camera/down/image_raw',
        description='Topic for downward webcam')
    forward_cam_topic_arg = DeclareLaunchArgument(
        'forward_cam_topic', default_value='/zedm/zed_node/left/image_rect_color',
        description='Topic for forward camera (ZED Mini left rectified)')
    down_cam_device_arg = DeclareLaunchArgument(
        'down_cam_device', default_value='/dev/video0',
        description='V4L2 device for downward webcam')
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic', default_value='/zedm/zed_node/odom',
        description='Odometry topic from VIO sensor')

    # Config
    pkg_share = get_package_share_directory('petrobras_mission')
    real_config = os.path.join(pkg_share, 'config', 'petrobras_params_real.yaml')

    # MAVROS (Real Hardware)
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[real_config, {
            'fcu_url': LaunchConfiguration('fcu_url'),
            'gcs_url': '',
            'target_system_id': 1,
            'target_component_id': 1,
            'fcu_protocol': 'v2.0',
            'use_sim_time': False,
        }])

    # Downward webcam driver (v4l2_camera)
    down_camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='down_camera',
        output='screen',
        parameters=[{
            'video_device': LaunchConfiguration('down_cam_device'),
            'image_size': [640, 480],
            'camera_frame_id': 'down_camera_link',
        }],
        remappings=[
            ('image_raw', LaunchConfiguration('down_cam_topic')),
        ])

    # ZED Mini VIO Bridge (bridges ZED odom to MAVROS vision_pose)
    vio_bridge_node = Node(
        package='petrobras_mission',
        executable='vio_bridge.py',
        name='vio_bridge',
        output='screen',
        parameters=[real_config, {
            'mavros_namespace': '/mavros',
            'odometry_topic': LaunchConfiguration('odom_topic'),
            'output_frame_id': 'odom',
            'odom_qos_reliable': False,
        }])

    # Arena Vision (real cameras, BEST_EFFORT QoS)
    arena_vision_node = Node(
        package='petrobras_mission',
        executable='arena_vision.py',
        name='arena_vision',
        output='screen',
        parameters=[real_config, {
            'camera_topic': LaunchConfiguration('down_cam_topic'),
            'forward_camera_topic': LaunchConfiguration('forward_cam_topic'),
        }])

    # Display Reader (real cameras)
    display_reader_node = Node(
        package='petrobras_mission',
        executable='display_reader.py',
        name='display_reader',
        output='screen',
        parameters=[real_config, {
            'camera_topic': LaunchConfiguration('down_cam_topic')}])

    # Package Handler (real cameras)
    package_handler_node = Node(
        package='petrobras_mission',
        executable='package_handler.py',
        name='package_handler',
        output='screen',
        parameters=[real_config, {
            'camera_topic': LaunchConfiguration('down_cam_topic')}])

    # Base Mapper
    base_mapper_node = Node(
        package='petrobras_mission',
        executable='base_mapper.py',
        name='base_mapper',
        output='screen',
        parameters=[real_config])

    # Navigation (delayed start)
    nav_node = Node(
        package='petrobras_mission',
        executable='petrobras_nav.py',
        name='petrobras_nav',
        output='screen',
        parameters=[real_config])

    # Mission Manager (delayed start)
    manager_node = Node(
        package='petrobras_mission',
        executable='petrobras_manager.py',
        name='petrobras_manager',
        output='screen',
        parameters=[real_config, {
            'use_mavros': True,
            'mavros_namespace': '/mavros',
            'active_phase': LaunchConfiguration('phase'),
        }])

    return LaunchDescription([
        OpaqueFunction(function=_clear_log),
        fcu_url_arg,
        phase_arg,
        down_cam_topic_arg,
        forward_cam_topic_arg,
        down_cam_device_arg,
        odom_topic_arg,
        mavros_node,
        down_camera_node,
        vio_bridge_node,
        arena_vision_node,
        base_mapper_node,
        display_reader_node,
        package_handler_node,
        TimerAction(
            period=5.0,
            actions=[nav_node, manager_node])
    ])
