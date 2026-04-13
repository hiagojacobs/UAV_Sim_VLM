#!/usr/bin/env python3
"""
VLM Challenge Launcher - REAL DRONE
Hardware: ZED Mini (Forward/VIO), Webcam (Downward), MAVROS FCU.
  challenge_id=1 : Cone impact on yellow arc (cone_detector + challenge_node)
  challenge_id=2 : Landing on moving pad   (vision_detector + challenge_node)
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


def _launch_challenge_nodes(context):
    """Resolve challenge_id at launch time and return the appropriate nodes."""
    challenge_id = context.launch_configurations.get('challenge_id', '1')
    fcu_url = LaunchConfiguration('fcu_url')
    down_cam_topic = LaunchConfiguration('down_cam_topic')
    zed_cam_topic = LaunchConfiguration('zed_cam_topic')
    zed_odom_topic = LaunchConfiguration('zed_odom_topic')

    pkg_share = get_package_share_directory('vlm_mission')
    config = os.path.join(pkg_share, 'config', 'mission_params_challenge_real.yaml')

    nodes = []

    # MAVROS (real hardware — serial port, no sim time)
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[config, {
            'fcu_url': fcu_url,
            'gcs_url': '',
            'target_system_id': 1,
            'target_component_id': 1,
            'fcu_protocol': 'v2.0',
            'use_sim_time': False,
            'conn/timesync_rate': 0.0,
            'conn/timesync_enabled': False,
        }]
    )
    nodes.append(mavros_node)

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
            ('image_raw', down_cam_topic),
        ]
    )
    nodes.append(down_camera_node)

    # Real VIO Bridge (ZED Odom → MAVROS)
    vio_bridge_node = Node(
        package='vlm_mission',
        executable='sim_vio_bridge.py',
        name='real_vio_bridge',
        output='screen',
        emulate_tty=True,
        parameters=[config, {
            'mavros_namespace': '/mavros',
            'odometry_topic': zed_odom_topic,
            'output_frame_id': 'odom',
            'odom_qos_reliable': False,
        }]
    )
    nodes.append(vio_bridge_node)

    # Challenge-specific detector nodes
    if challenge_id == '1':
        cone_node = Node(
            package='vlm_mission',
            executable='cone_detector_node.py',
            name='cone_detector',
            output='screen',
            emulate_tty=True,
            parameters=[config, {
                'camera_topic': zed_cam_topic,
            }]
        )
        nodes.append(cone_node)

    elif challenge_id == '2':
        # Challenge 2 uses TWO cameras:
        #   camera_topic      → ZED Mini (forward) for T1 marker detection during approach
        #   camera_down_topic → webcam (down) for pixel-based centering and landing
        vision_node = Node(
            package='vlm_mission',
            executable='vision_detector_node.py',
            name='vision_detector',
            output='screen',
            emulate_tty=True,
            parameters=[config, {
                'camera_topic': zed_cam_topic,
                'camera_down_topic': down_cam_topic,
            }]
        )
        nodes.append(vision_node)

    # Challenge node (delayed to let MAVROS + VIO connect first)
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
    delayed = TimerAction(period=8.0, actions=[challenge_node])
    nodes.append(delayed)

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
            'challenge_id', default_value='1',
            description='Challenge number: 1=cone impact, 2=moving landing pad'
        ),
        DeclareLaunchArgument(
            'fcu_url', default_value='/dev/ttyACM0:921600',
            description='FCU connection URL (serial for real drone)'
        ),
        DeclareLaunchArgument(
            'down_cam_topic', default_value='/camera/down/image_raw',
            description='Topic for downward webcam'
        ),
        DeclareLaunchArgument(
            'zed_cam_topic', default_value='/zedm/zed_node/left/image_rect_color',
            description='Topic for forward ZED camera'
        ),
        DeclareLaunchArgument(
            'zed_odom_topic', default_value='/zedm/zed_node/odom',
            description='Odometry topic from ZED Mini VIO'
        ),
        DeclareLaunchArgument(
            'down_cam_device', default_value='/dev/webcam_down',
            description='V4L2 device for downward webcam (run setup_webcam_udev.sh to create symlink)'
        ),
        DeclareLaunchArgument(
            'launch_rviz', default_value='true',
            description='Launch RViz2 with VLM visualization config'
        ),
        OpaqueFunction(function=_launch_challenge_nodes),
        rviz_node,
    ])
