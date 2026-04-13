#!/usr/bin/env python3
"""
vlm_copilot_race.launch.py — VLM Race + VLM Advisor (todo-en-uno).

Lanza el stack completo: MAVROS, VIO, detectores, race_manager (de vlm_copilot)
y vlm_race_advisor.  Reemplaza la necesidad de lanzar vlm_race por separado.

Modos:
  sitl  — PX4 SITL + Gazebo (por defecto)
  hitl  — Pixhawk real + Gazebo (sin hélices)
  real  — Pixhawk real + cámaras reales

Uso:
  ros2 launch vlm_copilot vlm_copilot_race.launch.py
  ros2 launch vlm_copilot vlm_copilot_race.launch.py mode:=real
  ros2 launch vlm_copilot vlm_copilot_race.launch.py vlm_model:=llava:7b
  ros2 launch vlm_copilot vlm_copilot_race.launch.py ollama_url:=http://192.168.1.10:11434
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# ── Log setup ──────────────────────────────────────────────────────────────

def _clear_logs(context):
    """Clear both mission.log and vlm_mission.log at launch time."""
    import os as _os
    from datetime import datetime

    log_dir = _os.path.expanduser('~/vlm_logs')
    _os.makedirs(log_dir, exist_ok=True)

    with open(_os.path.join(log_dir, 'mission.log'), 'w') as f:
        f.write('=== Race log cleared ===\n')

    try:
        from vlm_copilot.node_logger import clear_vlm_log
        clear_vlm_log()
    except Exception:
        with open(_os.path.join(log_dir, 'vlm_mission.log'), 'w') as f:
            f.write(
                f'=== VLM Mission session started at '
                f'{datetime.now().isoformat()} ===\n')
    return []


# ── Node launch ────────────────────────────────────────────────────────────

def _launch_nodes(context):
    mode       = LaunchConfiguration('mode').perform(context)
    fcu_url    = LaunchConfiguration('fcu_url').perform(context)
    down_cam   = LaunchConfiguration('down_cam_device').perform(context)
    vlm_model  = LaunchConfiguration('vlm_model').perform(context)
    ollama_url = LaunchConfiguration('ollama_url').perform(context)

    vlm_race_share = get_package_share_directory('vlm_race')
    vlm_copilot_share  = get_package_share_directory('vlm_copilot')

    # ── Mode-specific settings ─────────────────────────────────────
    if mode == 'real':
        race_config = os.path.join(
            vlm_race_share, 'config', 'race_params_real.yaml')
        use_sim_time = False
        fcu = fcu_url
        down_cam_topic = '/camera/down/image_raw'
        fwd_cam_topic  = '/zedm/zed_node/left/image_rect_color'
        zed_odom_topic = '/zedm/zed_node/odom'
        manager_delay  = 5.0
    elif mode == 'hitl':
        race_config = os.path.join(
            vlm_race_share, 'config', 'race_params_hitl.yaml')
        use_sim_time = False
        fcu = fcu_url
        down_cam_topic = '/camera/down/image_raw'
        fwd_cam_topic  = '/camera/forward/image_raw'
        zed_odom_topic = ''
        manager_delay  = 8.0
    else:  # sitl
        race_config = os.path.join(
            vlm_race_share, 'config', 'race_params_sitl.yaml')
        use_sim_time = True
        fcu = 'udp://:14540@'
        down_cam_topic = '/camera/down/image_raw'
        fwd_cam_topic  = '/camera/forward/image_raw'
        zed_odom_topic = ''
        manager_delay  = 3.0

    # VLM config
    vlm_config = os.path.join(
        vlm_copilot_share, 'config',
        'vlm_race_sitl.yaml' if mode != 'real' else 'vlm_race_real.yaml')
    if not os.path.exists(vlm_config):
        vlm_config = os.path.join(
            vlm_copilot_share, 'config', 'vlm_race_sitl.yaml')

    nodes = []

    # ── MAVROS ─────────────────────────────────────────────────────
    nodes.append(Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[race_config, {
            'fcu_url':             fcu,
            'gcs_url':             '',
            'target_system_id':    1,
            'target_component_id': 1,
            'fcu_protocol':        'v2.0',
            'use_sim_time':        use_sim_time,
            'conn/timesync_rate':    0.0,
            'conn/timesync_enabled': False,
        }],
    ))

    # ── Downward webcam driver (real mode only) ────────────────────
    if mode == 'real':
        nodes.append(Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='down_camera',
            output='screen',
            parameters=[{
                'video_device':   down_cam,
                'image_size':     [640, 480],
                'camera_frame_id': 'down_camera_link',
            }],
            remappings=[('image_raw', down_cam_topic)],
        ))

    # ── VIO Bridge (vlm_mission) ──────────────────────────────────
    vio_params = [race_config, {'mavros_namespace': '/mavros'}]
    if mode == 'real':
        vio_params.append({
            'odometry_topic':    zed_odom_topic,
            'output_frame_id':   'odom',
            'odom_qos_reliable': False,
        })
    nodes.append(Node(
        package='vlm_mission',
        executable='sim_vio_bridge.py',
        name='vio_bridge',
        output='screen',
        parameters=vio_params,
    ))

    # ── Vision Detector (vlm_mission) ─────────────────────────────
    nodes.append(Node(
        package='vlm_mission',
        executable='vision_detector_node.py',
        name='vision_detector',
        output='screen',
        parameters=[race_config, {'camera_topic': down_cam_topic}],
    ))

    # ── Gate Detector (vlm_race) ──────────────────────────────────
    nodes.append(Node(
        package='vlm_race',
        executable='gate_detector_node.py',
        name='gate_detector',
        output='screen',
        parameters=[race_config, {'camera_topic': fwd_cam_topic}],
    ))

    # ── Race Manager (from vlm_copilot — includes VLM integration) ───
    nodes.append(TimerAction(
        period=manager_delay,
        actions=[Node(
            package='vlm_copilot',
            executable='race_manager_node.py',
            name='race_manager',
            output='screen',
            parameters=[race_config, {
                'use_mavros':        True,
                'mavros_namespace':  '/mavros',
            }],
        )],
    ))

    # ── VLM Race Advisor (delayed for MAVROS + detectors to start) ─
    vlm_overrides = {}
    if vlm_model:
        vlm_overrides['vlm_model'] = vlm_model
    if ollama_url:
        vlm_overrides['ollama_url'] = ollama_url

    nodes.append(TimerAction(
        period=5.0,
        actions=[Node(
            package='vlm_copilot',
            executable='vlm_race_advisor_node.py',
            name='vlm_race_advisor_node',
            output='screen',
            parameters=[vlm_config, vlm_overrides],
            remappings=[
                ('/camera/forward/image_raw', fwd_cam_topic),
                ('/camera/down/image_raw',    down_cam_topic),
            ],
        )],
    ))

    return nodes


# ── LaunchDescription ──────────────────────────────────────────────────────

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=_clear_logs),

        DeclareLaunchArgument(
            'mode', default_value='sitl',
            description='Modo de despliegue: sitl | hitl | real'),

        DeclareLaunchArgument(
            'fcu_url', default_value='/dev/ttyACM0:921600',
            description='MAVROS FCU URL (ignorado en SITL)'),

        DeclareLaunchArgument(
            'down_cam_device', default_value='/dev/video0',
            description='Dispositivo V4L2 para cámara inferior (solo modo real)'),

        DeclareLaunchArgument(
            'vlm_model', default_value='llama3.2-vision:11b',
            description='Nombre del modelo en Ollama'),

        DeclareLaunchArgument(
            'ollama_url', default_value='http://localhost:11434',
            description='URL base del servidor Ollama'),

        OpaqueFunction(function=_launch_nodes),
    ])
