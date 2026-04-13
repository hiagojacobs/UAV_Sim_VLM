#!/usr/bin/env python3
"""
VLM Autonomous Race - Multi-mode Launch File

Supports three deployment modes:
  sitl  — PX4 SITL + Gazebo cameras (default)
  hitl  — Real Pixhawk + Gazebo cameras (REMOVE PROPELLERS!)
  real  — Real Pixhawk + real cameras (ZED Mini + webcam)

Usage:
  ros2 launch vlm_race vlm_race.launch.py                     # SITL
  ros2 launch vlm_race vlm_race.launch.py mode:=hitl           # HITL
  ros2 launch vlm_race vlm_race.launch.py mode:=real           # Real drone
  ros2 launch vlm_race vlm_race.launch.py mode:=real fcu_url:=/dev/ttyUSB0:921600
"""

import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    DeclareLaunchArgument, OpaqueFunction, TimerAction,
)
from launch.substitutions import LaunchConfiguration


def _clear_log(context):
    pkg = get_package_share_directory('vlm_race')
    scripts = os.path.join(
        os.path.dirname(pkg), '..', 'src', 'vlm_race', 'scripts')
    sys.path.insert(0, os.path.abspath(scripts))
    try:
        from node_logger import clear_mission_log
        clear_mission_log()
    except Exception:
        log_dir = os.path.expanduser('~/vlm_logs')
        os.makedirs(log_dir, exist_ok=True)
        with open(os.path.join(log_dir, 'mission.log'), 'w') as f:
            f.write('=== Race log cleared ===\n')
    return []


def _launch_nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    fcu_url = LaunchConfiguration('fcu_url').perform(context)
    down_cam_device = LaunchConfiguration('down_cam_device').perform(context)

    pkg_share = get_package_share_directory('vlm_race')

    # ── Select config and mode-specific settings ──────────────────
    if mode == 'real':
        config_file = os.path.join(
            pkg_share, 'config', 'race_params_real.yaml')
        use_sim_time = False
        fcu = fcu_url
        down_cam_topic = '/camera/down/image_raw'
        fwd_cam_topic = '/zedm/zed_node/left/image_rect_color'
        zed_odom_topic = '/zedm/zed_node/odom'
        manager_delay = 5.0
    elif mode == 'hitl':
        config_file = os.path.join(
            pkg_share, 'config', 'race_params_hitl.yaml')
        use_sim_time = False
        fcu = fcu_url
        down_cam_topic = '/camera/down/image_raw'
        fwd_cam_topic = '/camera/forward/image_raw'
        zed_odom_topic = ''
        manager_delay = 8.0
    else:  # sitl
        config_file = os.path.join(
            pkg_share, 'config', 'race_params_sitl.yaml')
        use_sim_time = True
        fcu = 'udp://:14540@'
        down_cam_topic = '/camera/down/image_raw'
        fwd_cam_topic = '/camera/forward/image_raw'
        zed_odom_topic = ''
        manager_delay = 3.0

    nodes = []

    # ── MAVROS ────────────────────────────────────────────────────
    nodes.append(Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[config_file, {
            'fcu_url': fcu,
            'gcs_url': '',
            'target_system_id': 1,
            'target_component_id': 1,
            'fcu_protocol': 'v2.0',
            'use_sim_time': use_sim_time,
            'conn/timesync_rate': 0.0,
            'conn/timesync_enabled': False,
        }],
    ))

    # ── Downward webcam driver (real mode only) ───────────────────
    if mode == 'real':
        nodes.append(Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='down_camera',
            output='screen',
            parameters=[{
                'video_device': down_cam_device,
                'image_size': [640, 480],
                'camera_frame_id': 'down_camera_link',
            }],
            remappings=[
                ('image_raw', down_cam_topic),
            ],
        ))

    # ── VIO Bridge (from vlm_mission) ────────────────────────────
    vio_params = [config_file, {'mavros_namespace': '/mavros'}]
    if mode == 'real':
        vio_params.append({
            'odometry_topic': zed_odom_topic,
            'output_frame_id': 'odom',
            'odom_qos_reliable': False,
        })
    nodes.append(Node(
        package='vlm_mission',
        executable='sim_vio_bridge.py',
        name='vio_bridge',
        output='screen',
        parameters=vio_params,
    ))

    # ── Vision Detector (from vlm_mission) ───────────────────────
    nodes.append(Node(
        package='vlm_mission',
        executable='vision_detector_node.py',
        name='vision_detector',
        output='screen',
        parameters=[config_file, {'camera_topic': down_cam_topic}],
    ))

    # ── Gate Detector (vlm_race) ─────────────────────────────────
    nodes.append(Node(
        package='vlm_race',
        executable='gate_detector_node.py',
        name='gate_detector',
        output='screen',
        parameters=[config_file, {'camera_topic': fwd_cam_topic}],
    ))

    # ── Race Manager (delayed to let MAVROS initialise) ───────────
    nodes.append(TimerAction(
        period=manager_delay,
        actions=[Node(
            package='vlm_race',
            executable='race_manager_node.py',
            name='race_manager',
            output='screen',
            parameters=[config_file, {
                'use_mavros': True,
                'mavros_namespace': '/mavros',
            }],
        )],
    ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=_clear_log),

        DeclareLaunchArgument(
            'mode', default_value='sitl',
            description='Deployment mode: sitl | hitl | real'),

        DeclareLaunchArgument(
            'fcu_url', default_value='/dev/ttyACM0:921600',
            description='MAVROS FCU URL (serial for real/HITL, ignored for SITL)'),

        DeclareLaunchArgument(
            'down_cam_device', default_value='/dev/video0',
            description='V4L2 device for downward webcam (real mode only)'),

        OpaqueFunction(function=_launch_nodes),
    ])
