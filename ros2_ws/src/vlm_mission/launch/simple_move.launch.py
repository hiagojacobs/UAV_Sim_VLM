#!/usr/bin/env python3
"""
VLM Air Simple Movement Test Launch File
Launches MAVROS and simple movement test node.
Sequence: Takeoff → Move 0.4m forward → Land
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
        default_value='true',
        description='Automatically start test after connection'
    )
    
    target_altitude_arg = DeclareLaunchArgument(
        'target_altitude',
        default_value='1.5',
        description='Target altitude for takeoff (meters)'
    )
    
    forward_distance_arg = DeclareLaunchArgument(
        'forward_distance',
        default_value='0.4',
        description='Distance to move forward (meters)'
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

    # Simple Movement Test Node
    simple_move_node = Node(
        package='vlm_mission',
        executable='simple_move_node.py',
        name='simple_move',
        output='screen',
        parameters=[{
            'mavros_namespace': '/mavros',
            'target_altitude': LaunchConfiguration('target_altitude'),
            'forward_distance': LaunchConfiguration('forward_distance'),
            'auto_start': LaunchConfiguration('auto_start')
        }]
    )

    return LaunchDescription([
        auto_start_arg,
        target_altitude_arg,
        forward_distance_arg,
        use_mavros_arg,
        mavros_node,
        simple_move_node
    ])
