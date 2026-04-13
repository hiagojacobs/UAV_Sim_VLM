#!/usr/bin/env python3
"""
VLM Challenge Launcher
Launches challenge-specific nodes for competition tasks.
  challenge_id=1 : Cone impact on yellow arc (cone_detector + challenge_node)
  challenge_id=2 : Landing on moving pad   (vision_detector + challenge_node)

Usage (SITL - default):
  ros2 launch vlm_mission vlm_challenge.launch.py challenge_id:=1

Usage (Real drone):
  ros2 launch vlm_mission vlm_challenge.launch.py mode:=real challenge_id:=1 fcu_url:=/dev/ttyACM0:921600
"""

import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction, ExecuteProcess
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


def _launch_challenge_nodes(context):
    mode = context.launch_configurations.get('mode', 'sitl')
    challenge_id = context.launch_configurations.get('challenge_id', '1')
    camera_topic = LaunchConfiguration('camera_topic')
    down_cam_topic = LaunchConfiguration('down_cam_topic')
    fcu_url = LaunchConfiguration('fcu_url')

    pkg_share = get_package_share_directory('vlm_mission')
    is_sim = mode == 'sitl'

    if mode == 'real':
        config = os.path.join(pkg_share, 'config', 'mission_params_challenge_real.yaml')
    else:
        config = os.path.join(pkg_share, 'config', 'mission_params_challenge_sitl.yaml')

    nodes = []

    mavros_params = {
        'fcu_url': fcu_url,
        'gcs_url': '',
        'target_system_id': 1,
        'target_component_id': 1,
        'fcu_protocol': 'v2.0',
        'conn/timesync_rate': 0.0,
        'conn/timesync_enabled': False,
    }
    if is_sim:
        mavros_params['use_sim_time'] = True

    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[config, mavros_params]
    )
    nodes.append(mavros_node)

    if is_sim:
        vio_node = Node(
            package='vlm_mission',
            executable='sim_vio_bridge.py',
            name='sim_vio_bridge',
            output='screen',
            emulate_tty=True,
            parameters=[config, {'mavros_namespace': '/mavros'}]
        )
        nodes.append(vio_node)

    if challenge_id == '1':
        cone_node = Node(
            package='vlm_mission',
            executable='cone_detector_node.py',
            name='cone_detector',
            output='screen',
            emulate_tty=True,
            parameters=[config, {'camera_topic': camera_topic}]
        )
        nodes.append(cone_node)
    elif challenge_id == '2':
        vision_node = Node(
            package='vlm_mission',
            executable='vision_detector_node.py',
            name='vision_detector',
            output='screen',
            emulate_tty=True,
            parameters=[config, {
                'camera_topic': camera_topic,
                'camera_down_topic': down_cam_topic,
            }]
        )
        nodes.append(vision_node)

    challenge_node = Node(
        package='vlm_mission',
        executable='challenge_node.py',
        name='challenge_node',
        output='screen',
        emulate_tty=True,
        parameters=[config, {
            'challenge_id': int(challenge_id),
            'use_mavros': True,
            'mavros_namespace': '/mavros',
        }]
    )
    delayed = TimerAction(period=5.0, actions=[challenge_node])
    nodes.append(delayed)

    # SITL-only: launch simulation scripts after takeoff
    if is_sim:
        try:
            sim_share = get_package_share_directory('uav_simulator')
            # ~30s delay: 5s challenge_node start + 12s EKF + 1s arm + 3s offboard + ~5s climb
            takeoff_delay = 30.0

            if challenge_id == '1':
                move_cone_script = os.path.join(sim_share, 'scripts', 'move_cone.py')
                if os.path.isfile(move_cone_script):
                    move_cone = ExecuteProcess(
                        cmd=['python3', move_cone_script],
                        output='screen'
                    )
                    nodes.append(TimerAction(period=takeoff_delay, actions=[move_cone]))

            elif challenge_id == '2':
                move_pad_script = os.path.join(sim_share, 'scripts', 'move_landing_pad.py')
                world_name = context.launch_configurations.get('gazebo_world_name', 'vlm_moving_landing')
                if os.path.isfile(move_pad_script):
                    move_pad = ExecuteProcess(
                        cmd=['python3', move_pad_script, world_name],
                        output='screen'
                    )
                    nodes.append(TimerAction(period=takeoff_delay, actions=[move_pad]))
        except Exception:
            pass

    return nodes


def generate_launch_description():
    pkg_share = get_package_share_directory('vlm_mission')
    rviz_config = os.path.join(pkg_share, 'config', 'vlm_rviz.rviz')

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
        DeclareLaunchArgument(
            'mode', default_value='sitl',
            description='Deployment mode: sitl, hitl, or real'
        ),
        DeclareLaunchArgument(
            'challenge_id', default_value='1',
            description='Challenge number: 1=cone impact, 2=moving landing pad'
        ),
        DeclareLaunchArgument(
            'camera_topic', default_value='/camera/forward/image_raw',
            description='Forward camera topic (SITL: /camera/forward/image_raw, real: /zedm/zed_node/left/image_rect_color)'
        ),
        DeclareLaunchArgument(
            'down_cam_topic', default_value='/camera/down/image_raw',
            description='Downward camera topic for challenge 2 centering/landing '
                        '(SITL: /camera/down/image_raw, real: set to your webcam topic)'
        ),
        DeclareLaunchArgument(
            'fcu_url', default_value='udp://:14540@',
            description='FCU connection URL (udp for SITL, serial for real)'
        ),
        DeclareLaunchArgument(
            'launch_rviz', default_value='false',
            description='Launch RViz2 with VLM visualization config'
        ),
        DeclareLaunchArgument(
            'gazebo_world_name', default_value='vlm_moving_landing',
            description='Gazebo world name (must match the running sim, e.g. when using launch_vlm.sh ... moving)'
        ),
        OpaqueFunction(function=_launch_challenge_nodes),
        rviz_node,
    ])
