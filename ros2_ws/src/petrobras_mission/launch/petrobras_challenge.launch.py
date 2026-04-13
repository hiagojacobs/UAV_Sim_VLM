#!/usr/bin/env python3
"""
Petrobras Robotics Challenge - Per-Phase Challenge Launcher (SITL)

Convenience launcher that starts BOTH the Gazebo simulation (with the
correct world for the chosen phase) and all Petrobras mission nodes.

Phase-to-world mapping:
  1 -> petrobras_arena    (Localization and Mapping)
  2 -> petrobras_phase2   (Defect Detection / Inspection)
  3 -> petrobras_phase3   (Gas Leak Monitoring)
  4 -> petrobras_phase4   (Equipment Transport)

Usage:
  # Phase 1 (full arena, mapping):
  ros2 launch petrobras_mission petrobras_challenge.launch.py phase:=1

  # Phase 3 (gas monitoring, dedicated world):
  ros2 launch petrobras_mission petrobras_challenge.launch.py phase:=3

  # Phase 4 with custom vehicle model:
  ros2 launch petrobras_mission petrobras_challenge.launch.py phase:=4 vehicle:=x500_vlm
"""

import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    DeclareLaunchArgument, TimerAction, OpaqueFunction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PHASE_WORLD_MAP = {
    '1': 'phase1',
    '2': 'phase2',
    '3': 'phase3',
    '4': 'phase4',
}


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


def _launch_phase_nodes(context):
    """Resolve phase at launch time, start sim + mission nodes."""
    phase = context.launch_configurations.get('phase', '1')
    vehicle = context.launch_configurations.get('vehicle', 'x500_vlm')
    camera_topic = LaunchConfiguration('camera_topic')

    pkg_petrobras = get_package_share_directory('petrobras_mission')
    sitl_config = os.path.join(pkg_petrobras, 'config', 'petrobras_params_sitl.yaml')

    world_key = PHASE_WORLD_MAP.get(phase, 'phase1')

    nodes = []

    # Include the uav_simulator launch for the correct phase/world
    try:
        sim_pkg = get_package_share_directory('uav_simulator')
        sim_launch = os.path.join(sim_pkg, 'launch', 'petrobras_sim.launch.py')
        if os.path.isfile(sim_launch):
            sim_include = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(sim_launch),
                launch_arguments={
                    'vehicle': vehicle,
                    'phase': world_key,
                }.items())
            nodes.append(sim_include)
    except Exception:
        pass

    # MAVROS
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[sitl_config, {
            'fcu_url': 'udp://:14540@',
            'gcs_url': '',
            'target_system_id': 1,
            'target_component_id': 1,
            'fcu_protocol': 'v2.0',
            'use_sim_time': True,
            'conn/timesync_rate': 0.0,
            'conn/timesync_enabled': False,
        }])
    nodes.append(mavros_node)

    # VIO Bridge (Gazebo odometry -> MAVROS vision_pose)
    vio_bridge_node = Node(
        package='petrobras_mission',
        executable='vio_bridge.py',
        name='vio_bridge',
        output='screen',
        parameters=[sitl_config, {'mavros_namespace': '/mavros'}])
    nodes.append(vio_bridge_node)

    # Arena Vision
    arena_vision_node = Node(
        package='petrobras_mission',
        executable='arena_vision.py',
        name='arena_vision',
        output='screen',
        parameters=[sitl_config, {'camera_topic': camera_topic}])
    nodes.append(arena_vision_node)

    # Display Reader (needed for phase 3)
    display_reader_node = Node(
        package='petrobras_mission',
        executable='display_reader.py',
        name='display_reader',
        output='screen',
        parameters=[sitl_config, {'camera_topic': camera_topic}])
    nodes.append(display_reader_node)

    # Package Handler (needed for phase 4)
    package_handler_node = Node(
        package='petrobras_mission',
        executable='package_handler.py',
        name='package_handler',
        output='screen',
        parameters=[sitl_config, {'camera_topic': camera_topic}])
    nodes.append(package_handler_node)

    # Navigation + Manager (delayed for MAVROS startup)
    nav_node = Node(
        package='petrobras_mission',
        executable='petrobras_nav.py',
        name='petrobras_nav',
        output='screen',
        parameters=[sitl_config])

    manager_node = Node(
        package='petrobras_mission',
        executable='petrobras_manager.py',
        name='petrobras_manager',
        output='screen',
        parameters=[sitl_config, {
            'use_mavros': True,
            'active_phase': int(phase),
        }])

    delayed = TimerAction(period=8.0, actions=[nav_node, manager_node])
    nodes.append(delayed)

    return nodes


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=_clear_log),
        DeclareLaunchArgument(
            'phase', default_value='1',
            description='Challenge phase: 1=Mapping, 2=Inspection, 3=Gas, 4=Transport'),
        DeclareLaunchArgument(
            'vehicle', default_value='x500_vlm',
            description='Vehicle model for Gazebo simulation'),
        DeclareLaunchArgument(
            'camera_topic', default_value='/camera/down/image_raw',
            description='Downward camera topic'),
        OpaqueFunction(function=_launch_phase_nodes),
    ])
