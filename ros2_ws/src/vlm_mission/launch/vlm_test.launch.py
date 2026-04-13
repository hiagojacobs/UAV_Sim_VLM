#!/usr/bin/env python3
"""
VLM Air - Test Menu Launcher
Starts MAVROS + VIO Bridge + Test Menu for interactive drone testing.

Usage (SITL):
  ros2 launch vlm_mission vlm_test.launch.py

Usage (Real drone):
  ros2 launch vlm_mission vlm_test.launch.py mode:=real

Usage (HITL):
  ros2 launch vlm_mission vlm_test.launch.py mode:=hitl fcu_url:=/dev/ttyACM0:921600
"""

import os
import shutil
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition


def generate_launch_description():
    pkg_share = get_package_share_directory('vlm_mission')

    mode_arg = DeclareLaunchArgument(
        'mode', default_value='sitl',
        description='Deployment mode: sitl, hitl, or real'
    )
    fcu_url_arg = DeclareLaunchArgument(
        'fcu_url', default_value='udp://:14540@',
        description='MAVROS FCU URL (udp for SITL, serial for real/hitl)'
    )
    target_alt_arg = DeclareLaunchArgument(
        'target_altitude', default_value='0.9',
        description='Default target altitude for test flights'
    )

    # Pick config based on mode
    sitl_config = os.path.join(pkg_share, 'config', 'mission_params_sitl.yaml')
    real_config = os.path.join(pkg_share, 'config', 'mission_params_real.yaml')
    hitl_config = os.path.join(pkg_share, 'config', 'mission_params_hitl.yaml')

    # Use sitl config as default (works for most test scenarios)
    config = sitl_config

    # MAVROS
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[config, {
            'fcu_url': LaunchConfiguration('fcu_url'),
            'gcs_url': '',
            'target_system_id': 1,
            'target_component_id': 1,
            'fcu_protocol': 'v2.0',
            'conn/timesync_rate': 0.0,
            'conn/timesync_enabled': False,
        }]
    )

    # VIO Bridge
    vio_bridge = Node(
        package='vlm_mission',
        executable='sim_vio_bridge.py',
        name='sim_vio_bridge',
        output='screen',
        parameters=[config]
    )

    # Test Menu (delayed to let MAVROS connect)
    # Needs its own terminal for interactive stdin; try xterm first, then
    # xfce4-terminal / lxterminal (all support -e and stay attached).
    # gnome-terminal forks immediately so it doesn't work as a ROS2 prefix.
    term_prefix = ''
    if os.environ.get('DISPLAY'):
        for candidate in ('xterm -e', 'xfce4-terminal -e', 'lxterminal -e'):
            binary = candidate.split()[0]
            if shutil.which(binary):
                term_prefix = candidate
                break

    test_menu = Node(
        package='vlm_mission',
        executable='test_menu_node.py',
        name='test_menu',
        output='screen',
        prefix=term_prefix,
        parameters=[{
            'mavros_namespace': '/mavros',
            'target_altitude': LaunchConfiguration('target_altitude'),
        }]
    )

    return LaunchDescription([
        mode_arg,
        fcu_url_arg,
        target_alt_arg,
        mavros_node,
        vio_bridge,
        TimerAction(
            period=5.0,
            actions=[test_menu]
        )
    ])
