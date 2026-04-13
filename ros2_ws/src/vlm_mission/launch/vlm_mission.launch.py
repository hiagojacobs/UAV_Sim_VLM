#!/usr/bin/env python3
"""
VLM Air Mission - Default SITL Launcher (loads YAML)
"""

import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction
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
    camera_topic_arg = DeclareLaunchArgument(
        'camera_topic', default_value='/camera/down/image_raw',
        description='Topic for downward-facing camera'
    )
    
    use_mavros_arg = DeclareLaunchArgument(
        'use_mavros', default_value='true',
        description='Whether to use MAVROS services'
    )
    
    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz', default_value='true',
        description='Launch RViz2 with VLM visualization config'
    )

    # Path to SITL config file
    pkg_share = get_package_share_directory('vlm_mission')
    sitl_config = os.path.join(pkg_share, 'config', 'mission_params_sitl.yaml')
    rviz_config = os.path.join(pkg_share, 'config', 'vlm_rviz.rviz')

    # Common parameters for all SITL nodes
    common_params = [{'use_sim_time': True}]

    # Nodes with YAML injection
    nodes = [
        Node(
            package='vlm_mission', 
            executable='sim_vio_bridge.py', 
            name='sim_vio_bridge', 
            output='screen', 
            parameters=[sitl_config, {'mavros_namespace': '/mavros', 'use_sim_time': True}]
        ),
        Node(
            package='vlm_mission', 
            executable='vision_detector_node.py', 
            name='vision_detector', 
            output='screen', 
            parameters=[sitl_config, {'camera_topic': LaunchConfiguration('camera_topic'), 'use_sim_time': True}]
        ),
        Node(
            package='vlm_mission', 
            executable='qr_reader_node.py', 
            name='qr_reader', 
            output='screen', 
            parameters=[sitl_config, {'camera_topic': LaunchConfiguration('camera_topic'), 'use_sim_time': True}]
        ),
        Node(
            package='vlm_mission', 
            executable='obstacle_detector_node.py', 
            name='obstacle_detector', 
            output='screen', 
            parameters=[sitl_config, {'use_sim_time': True}]
        ),
        Node(
            package='vlm_mission', 
            executable='navigation_node.py', 
            name='navigation', 
            output='screen', 
            parameters=[sitl_config, {'camera_topic': LaunchConfiguration('camera_topic'), 'use_sim_time': True}]
        ),
        Node(
            package='vlm_mission', 
            executable='mission_manager_node.py', 
            name='mission_manager', 
            output='screen', 
            parameters=[sitl_config, {
                'use_mavros': LaunchConfiguration('use_mavros'), 
                'mavros_namespace': '/mavros',
                'use_sim_time': True
            }]
        ),
        Node(
            package='mavros', 
            executable='mavros_node', 
            namespace='mavros', 
            output='screen', 
            parameters=[sitl_config, {
                'fcu_url': 'udp://:14540@', 
                'target_system_id': 1, 
                'target_component_id': 1, 
                'fcu_protocol': 'v2.0',
                'use_sim_time': True,
                'conn/timesync_rate': 0.0,
                'conn/timesync_enabled': False
            }]
        ),
        Node(
            package='vlm_mission',
            executable='param_config_node.py',
            name='param_config',
            output='screen',
            parameters=[{
                'mavros_namespace': '/mavros',
                'config_file': sitl_config,
                'auto_configure': True,
                'use_sim_time': True
            }]
        )
    ]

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
        camera_topic_arg,
        use_mavros_arg,
        launch_rviz_arg,
        *nodes,
        rviz_node,
    ])
