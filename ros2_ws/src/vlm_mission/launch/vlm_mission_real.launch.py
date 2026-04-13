#!/usr/bin/env python3
"""
VLM Air Mission - REAL DRONE Launcher
Hardware: ZED Mini (Forward/VIO), Webcam (Downward), MAVROS FCU.
Includes camera driver nodes for real hardware.
"""

import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    # Arguments for hardware configuration
    fcu_url_arg = DeclareLaunchArgument(
        'fcu_url', default_value='/dev/ttyACM0:57600',
        description='MAVROS FCU URL (Serial port)'
    )
    
    down_cam_topic_arg = DeclareLaunchArgument(
        'down_cam_topic', default_value='/camera/down/image_raw',
        description='Topic for downward webcam (Line following)'
    )
    
    zed_cam_topic_arg = DeclareLaunchArgument(
        'zed_cam_topic', default_value='/zedm/zed_node/left/image_rect_color',
        description='Topic for forward ZED camera (Obstacles/Target)'
    )

    zed_odom_topic_arg = DeclareLaunchArgument(
        'zed_odom_topic', default_value='/zedm/zed_node/odom',
        description='Odometry topic from ZED Mini VIO'
    )

    down_cam_device_arg = DeclareLaunchArgument(
        'down_cam_device', default_value='/dev/webcam_down',
        description='V4L2 device for downward webcam (run setup_webcam_udev.sh to create symlink)'
    )

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz', default_value='true',
        description='Launch RViz2 with VLM visualization config'
    )

    # Path to config file
    pkg_share = get_package_share_directory('vlm_mission')
    real_config = os.path.join(pkg_share, 'config', 'mission_params_real.yaml')
    rviz_config = os.path.join(pkg_share, 'config', 'vlm_rviz.rviz')

    # 1. ZED Mini camera driver (zed-ros2-wrapper)
    zed_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('zed_wrapper'),
            '/launch/zed_camera.launch.py'
        ]),
        launch_arguments={
            'camera_model': 'zedm',
            'camera_name': 'zedm',
        }.items()
    )

    # 2. MAVROS Node (Real Hardware)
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
            'conn/timesync_rate': 0.0,
            'conn/timesync_enabled': False
        }]
    )

    # 2. Downward webcam driver (v4l2_camera)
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
        ]
    )

    # 3. Real VIO Bridge (Bridges ZED Odom to MAVROS with sanitization)
    vio_bridge_node = Node(
        package='vlm_mission',
        executable='sim_vio_bridge.py',
        name='real_vio_bridge',
        output='screen',
        emulate_tty=True,
        parameters=[real_config, {
            'mavros_namespace': '/mavros',
            'odometry_topic': LaunchConfiguration('zed_odom_topic'),
            'output_frame_id': 'odom',
            'odom_qos_reliable': False,
        }]
    )

    # 4. Vision Detector Node (Uses Downward Webcam for Line/Pad)
    vision_detector_node = Node(
        package='vlm_mission',
        executable='vision_detector_node.py',
        name='vision_detector',
        output='screen',
        emulate_tty=True,
        parameters=[real_config, {'camera_topic': LaunchConfiguration('down_cam_topic')}]
    )

    # 5. QR Reader Node (Uses Downward Webcam)
    qr_node = Node(
        package='vlm_mission',
        executable='qr_reader_node.py',
        name='qr_reader',
        output='screen',
        emulate_tty=True,
        parameters=[real_config, {
            'camera_topic': LaunchConfiguration('down_cam_topic'),
            'front_camera_topic': LaunchConfiguration('zed_cam_topic'),
        }]
    )

    # 6. Obstacle Detector Node (Uses ZED Forward Camera)
    obstacle_node = Node(
        package='vlm_mission',
        executable='obstacle_detector_node.py',
        name='obstacle_detector',
        output='screen',
        emulate_tty=True,
        parameters=[real_config, {'camera_topic': LaunchConfiguration('zed_cam_topic')}]
    )

    # 6b. Depth Avoidance Node (Uses ZED depth)
    depth_avoidance_node = Node(
        package='vlm_mission',
        executable='depth_avoidance_node.py',
        name='depth_avoidance_node',
        output='screen',
        emulate_tty=True,
        parameters=[real_config]
    )

    # 7. Navigation Node
    nav_node = Node(
        package='vlm_mission',
        executable='navigation_node.py',
        name='navigation',
        output='screen',
        emulate_tty=True,
        parameters=[real_config]
    )

    # 8. Mission Manager Node
    mission_node = Node(
        package='vlm_mission',
        executable='mission_manager_node.py',
        name='mission_manager',
        output='screen',
        emulate_tty=True,
        parameters=[real_config, {
            'use_mavros': True,
            'mavros_namespace': '/mavros'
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
        down_cam_topic_arg,
        zed_cam_topic_arg,
        zed_odom_topic_arg,
        down_cam_device_arg,
        launch_rviz_arg,
        zed_camera_launch,
        mavros_node,
        down_camera_node,
        vio_bridge_node,
        vision_detector_node,
        qr_node,
        obstacle_node,
        depth_avoidance_node,
        rviz_node,
        TimerAction(
            period=10.0,
            actions=[nav_node, mission_node]
        )
    ])
