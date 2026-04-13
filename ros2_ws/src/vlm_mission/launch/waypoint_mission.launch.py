#!/usr/bin/env python3
"""
VLM Air Waypoint Mission Launch File
Launches MAVROS and waypoint mission node for navigation testing.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition


def generate_launch_description():
    # Arguments
    auto_start_arg = DeclareLaunchArgument(
        'auto_start',
        default_value='false',
        description='Automatically start mission after connection'
    )
    
    mission_altitude_arg = DeclareLaunchArgument(
        'mission_altitude',
        default_value='2.0',
        description='Mission flight altitude (meters)'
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

    # Waypoint Mission Node
    waypoint_mission_node = Node(
        package='vlm_mission',
        executable='waypoint_mission_node.py',
        name='waypoint_mission',
        output='screen',
        parameters=[{
            'mavros_namespace': '/mavros',
            'mission_altitude': LaunchConfiguration('mission_altitude'),
            'auto_start': LaunchConfiguration('auto_start')
        }]
    )

    return LaunchDescription([
        auto_start_arg,
        mission_altitude_arg,
        use_mavros_arg,
        mavros_node,
        waypoint_mission_node
    ])
