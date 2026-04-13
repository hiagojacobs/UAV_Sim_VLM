#!/usr/bin/env python3
"""
vlm_copilot_preplan.launch.py — VLM Pre-race Arena Scanner (Idea 5: Pre-planner)
==============================================================================
Launches a dedicated pre-race mission where the drone:
  1. Takes off to a configurable scan altitude.
  2. Rotates 360° in configurable steps.
  3. At each heading, calls the VLM to detect gates / track features.
  4. Synthesises all observations into a RacePlan via a text-only Ollama call.
  5. Publishes the plan on /vlm/vlm/race_plan (JSON) and saves it to disk.
  6. Returns home and lands automatically.

Usage (SITL, default 8-step scan at 2.5 m):
  ros2 launch vlm_copilot vlm_copilot_preplan.launch.py

Override scan parameters:
  ros2 launch vlm_copilot vlm_copilot_preplan.launch.py \\
      scan_steps:=12 scan_altitude:=3.0 vlm_model:=llama3.2-vision:11b

Listen to the published plan in another terminal:
  ros2 topic echo /vlm/vlm/race_plan

Prerequisites:
  - Gazebo + PX4 SITL running (any world with the race arena):
      cd ~/Desarrollo/uav_sim
      ./ros2_ws/src/uav_simulator/scripts/launch_vlm.sh race
  - Ollama running with the vision model:
      ollama pull llama3.2-vision:11b

Output:
  /vlm/vlm/race_plan        — std_msgs/String (JSON)  — race strategy
  /vlm/vlm/preplan_active   — std_msgs/Bool            — mission alive
  /vlm/vlm/scan_status      — std_msgs/String          — per-step progress
  /tmp/vlm_race_plan.json   — saved plan file
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _clear_log(context):
    """Truncate ~/vlm_logs/vlm_mission.log and write a fresh session header."""
    try:
        pkg_share = get_package_share_directory('vlm_copilot')
        site_pkgs = os.path.join(
            os.path.dirname(pkg_share), '..', 'lib', 'python3',
            'site-packages')
        sys.path.insert(0, os.path.abspath(site_pkgs))
        from vlm_copilot.node_logger import clear_vlm_log
        clear_vlm_log()
    except Exception:
        log_dir = os.path.expanduser('~/vlm_logs')
        os.makedirs(log_dir, exist_ok=True)
        from datetime import datetime
        with open(os.path.join(log_dir, 'vlm_mission.log'), 'w') as f:
            f.write(f'=== VLM PrePlan session started at {datetime.now().isoformat()} ===\n')
    return []


def _launch_nodes(context):
    mode   = context.launch_configurations.get('mode', 'sitl')
    is_sim = (mode == 'sitl')

    pkg_share = get_package_share_directory('vlm_copilot')
    config    = os.path.join(pkg_share, 'config', 'vlm_preplan_sitl.yaml')

    fcu_url      = LaunchConfiguration('fcu_url')
    camera_topic = LaunchConfiguration('camera_topic')
    vlm_model    = LaunchConfiguration('vlm_model')
    ollama_url   = LaunchConfiguration('ollama_url')
    scan_steps   = LaunchConfiguration('scan_steps')
    scan_alt     = LaunchConfiguration('scan_altitude')
    auto_start   = LaunchConfiguration('auto_start')
    save_path    = LaunchConfiguration('save_plan_path')

    nodes = []

    # ---- MAVROS ----
    mavros_params = {
        'fcu_url':              fcu_url,
        'gcs_url':              '',
        'target_system_id':     1,
        'target_component_id':  1,
        'fcu_protocol':         'v2.0',
        'conn/timesync_rate':   0.0,
        'conn/timesync_enabled': False,
    }
    if is_sim:
        mavros_params['use_sim_time'] = True

    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[config, mavros_params],
    )
    nodes.append(mavros_node)

    # ---- sim_vio_bridge (SITL only) ----
    if is_sim:
        vio_node = Node(
            package='vlm_mission',
            executable='sim_vio_bridge.py',
            name='sim_vio_bridge',
            output='screen',
            parameters=[config, {
                'mavros_namespace': '/mavros',
                'use_sim_time':     True,
            }],
        )
        nodes.append(vio_node)

    # ---- VLM Pre-planner Node (delayed 5 s to let MAVROS connect) ----
    preplan_node = Node(
        package='vlm_copilot',
        executable='vlm_preplanner_node.py',
        name='vlm_preplanner_node',
        output='screen',
        parameters=[config, {
            'mavros_namespace': '/mavros',
            'camera_topic':     camera_topic,
            'vlm_model':        vlm_model,
            'ollama_url':       ollama_url,
            'scan_steps':       scan_steps,
            'scan_altitude':    scan_alt,
            'auto_start':       auto_start,
            'save_plan_path':   save_path,
        }],
    )
    nodes.append(TimerAction(period=5.0, actions=[preplan_node]))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        # ---- Launch arguments ----
        DeclareLaunchArgument(
            'mode', default_value='sitl',
            description='Deployment mode: sitl or real',
        ),
        DeclareLaunchArgument(
            'fcu_url', default_value='udp://:14540@',
            description='FCU connection URL',
        ),
        DeclareLaunchArgument(
            'camera_topic', default_value='/camera/forward/image_raw',
            description='Forward camera topic for arena scanning',
        ),
        DeclareLaunchArgument(
            'vlm_model', default_value='llama3.2-vision:11b',
            description='Ollama model name for vision inference',
        ),
        DeclareLaunchArgument(
            'ollama_url', default_value='http://localhost:11434',
            description='Ollama REST API base URL',
        ),
        DeclareLaunchArgument(
            'scan_steps', default_value='8',
            description='Number of rotation stops for the 360° scan (8 = 45° per step)',
        ),
        DeclareLaunchArgument(
            'scan_altitude', default_value='2.5',
            description='Altitude in metres at which to perform the arena scan',
        ),
        DeclareLaunchArgument(
            'auto_start', default_value='true',
            description='Automatically start the pre-planning state machine',
        ),
        DeclareLaunchArgument(
            'save_plan_path', default_value='/tmp/vlm_race_plan.json',
            description='Filesystem path where the JSON race plan is saved',
        ),
        # ---- Nodes ----
        OpaqueFunction(function=_clear_log),
        OpaqueFunction(function=_launch_nodes),
    ])
