#!/usr/bin/env python3
"""
VLM Air Mission - HITL (Hardware In The Loop) Launcher

Gazebo provides simulated cameras and world.
PX4 runs on the REAL Pixhawk connected via USB/serial.
Motors spin for real -- REMOVE PROPELLERS before testing!

Usage:
  # Default (Pixhawk on /dev/ttyACM0):
  ros2 launch vlm_mission vlm_mission_hitl.launch.py

  # Custom serial port:
  ros2 launch vlm_mission vlm_mission_hitl.launch.py fcu_url:=/dev/ttyUSB0:57600

Prerequisites:
  1. Set SYS_HITL=1 in PX4 parameters (via QGroundControl)
  2. Connect Pixhawk via USB
  3. REMOVE ALL PROPELLERS
  4. Launch Gazebo with the VLM world separately (or include it here)
"""

import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition


def _clear_log(context):
    pkg = get_package_share_directory('vlm_mission')
    scripts = os.path.join(os.path.dirname(pkg), '..', 'src', 'vlm_mission', 'scripts')
    sys.path.insert(0, os.path.abspath(scripts))
    try:
        from node_logger import clear_mission_log
        clear_mission_log()
    except Exception:
        log_dir = os.path.expanduser('~/vlm_logs')
        os.makedirs(log_dir, exist_ok=True)
        with open(os.path.join(log_dir, 'mission.log'), 'w') as f:
            f.write('=== Mission log cleared ===\n')
    return []

def generate_launch_description():
    # Arguments
    fcu_url_arg = DeclareLaunchArgument(
        'fcu_url', default_value='/dev/ttyACM0:57600',
        description='MAVROS FCU URL for real Pixhawk (serial)'
    )

    camera_topic_arg = DeclareLaunchArgument(
        'camera_topic', default_value='/camera/down/image_raw',
        description='Gazebo simulated downward camera topic'
    )

    use_mavros_arg = DeclareLaunchArgument(
        'use_mavros', default_value='true',
        description='Whether to use MAVROS services'
    )

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz', default_value='true',
        description='Launch RViz2 with VLM visualization config'
    )

    # Config
    pkg_share = get_package_share_directory('vlm_mission')
    hitl_config = os.path.join(pkg_share, 'config', 'mission_params_hitl.yaml')
    rviz_config = os.path.join(pkg_share, 'config', 'vlm_rviz.rviz')

    # 1. MAVROS Node -- connects to REAL Pixhawk via USB serial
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
            'conn/timesync_rate': 0.0,
            'conn/timesync_enabled': False,
        }]
    )

    # 2. Simulated VIO Bridge (Gazebo odometry → MAVROS)
    sim_vio_node = Node(
        package='vlm_mission',
        executable='sim_vio_bridge.py',
        name='sim_vio_bridge',
        output='screen',
        emulate_tty=True,
        parameters=[hitl_config, {'mavros_namespace': '/mavros'}]
    )

    # 3. Vision Detector Node (Gazebo cameras)
    vision_detector_node = Node(
        package='vlm_mission',
        executable='vision_detector_node.py',
        name='vision_detector',
        output='screen',
        emulate_tty=True,
        parameters=[hitl_config, {
            'camera_topic': LaunchConfiguration('camera_topic'),
        }]
    )

    # 4. QR Reader Node (Gazebo cameras)
    qr_node = Node(
        package='vlm_mission',
        executable='qr_reader_node.py',
        name='qr_reader',
        output='screen',
        emulate_tty=True,
        parameters=[hitl_config, {
            'camera_topic': LaunchConfiguration('camera_topic'),
        }]
    )

    # 5. Obstacle Detector Node (Gazebo forward camera from YAML)
    obstacle_node = Node(
        package='vlm_mission',
        executable='obstacle_detector_node.py',
        name='obstacle_detector',
        output='screen',
        emulate_tty=True,
        parameters=[hitl_config]
    )

    # 6. Depth Avoidance Node (Gazebo depth camera)
    depth_avoidance_node = Node(
        package='vlm_mission',
        executable='depth_avoidance_node.py',
        name='depth_avoidance_node',
        output='screen',
        emulate_tty=True,
        parameters=[hitl_config]
    )

    # 7. Navigation Node
    nav_node = Node(
        package='vlm_mission',
        executable='navigation_node.py',
        name='navigation',
        output='screen',
        emulate_tty=True,
        parameters=[hitl_config, {
            'camera_topic': LaunchConfiguration('camera_topic'),
        }]
    )

    # 8. Mission Manager Node
    mission_node = Node(
        package='vlm_mission',
        executable='mission_manager_node.py',
        name='mission_manager',
        output='screen',
        emulate_tty=True,
        parameters=[hitl_config, {
            'use_mavros': LaunchConfiguration('use_mavros'),
            'mavros_namespace': '/mavros',
        }]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('launch_rviz'))
    )

    return LaunchDescription([
        OpaqueFunction(function=_clear_log),
        fcu_url_arg,
        camera_topic_arg,
        use_mavros_arg,
        launch_rviz_arg,
        mavros_node,
        sim_vio_node,
        vision_detector_node,
        qr_node,
        obstacle_node,
        depth_avoidance_node,
        rviz_node,
        TimerAction(
            period=8.0,
            actions=[nav_node, mission_node]
        )
    ])
