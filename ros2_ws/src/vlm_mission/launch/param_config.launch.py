#!/usr/bin/env python3
"""
VLM Air Parameter Configuration Launch File
Launches parameter configuration node to apply PX4 settings.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition


def generate_launch_description():
    # Arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value='../config/vlm_drone.yaml',
        description='Path to parameter configuration YAML file'
    )
    
    auto_configure_arg = DeclareLaunchArgument(
        'auto_configure',
        default_value='true',
        description='Automatically apply parameters on startup'
    )

    use_mavros_arg = DeclareLaunchArgument(
        'use_mavros',
        default_value='true',
        description='Launch MAVROS node'
    )

    # MAVROS Node for SITL
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        namespace='mavros',
        output='screen',
        parameters=[{
            'fcu_url': 'udp://:14540@',
            'gcs_url': '',
            'target_system_id': 1,
            'target_component_id': 1,
            'fcu_protocol': 'v2.0',
        }],
        condition=IfCondition(LaunchConfiguration('use_mavros'))
    )

    # Parameter Configuration Node
    param_config_node = Node(
        package='vlm_mission',
        executable='param_config_node.py',
        name='param_config',
        output='screen',
        parameters=[{
            'mavros_namespace': '/mavros',
            'config_file': LaunchConfiguration('config_file'),
            'auto_configure': LaunchConfiguration('auto_configure')
        }]
    )

    return LaunchDescription([
        config_file_arg,
        auto_configure_arg,
        use_mavros_arg,
        mavros_node,
        param_config_node
    ])
