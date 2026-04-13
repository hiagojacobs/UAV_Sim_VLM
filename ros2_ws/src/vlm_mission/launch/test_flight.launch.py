#!/usr/bin/env python3
"""
VLM Air Test Flight Launch File
Launches MAVROS and test flight node for basic flight testing.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess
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
        default_value='2.0',
        description='Target altitude for takeoff (meters)'
    )
    
    hover_duration_arg = DeclareLaunchArgument(
        'hover_duration',
        default_value='10.0',
        description='Duration to hover at altitude (seconds)'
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

    # Test Flight Node
    test_flight_node = Node(
        package='vlm_mission',
        executable='test_flight_node.py',
        name='test_flight',
        output='screen',
        parameters=[{
            'mavros_namespace': '/mavros',
            'target_altitude': LaunchConfiguration('target_altitude'),
            'hover_duration': LaunchConfiguration('hover_duration'),
            'auto_start': LaunchConfiguration('auto_start')
        }]
    )

    return LaunchDescription([
        auto_start_arg,
        target_altitude_arg,
        hover_duration_arg,
        use_mavros_arg,
        mavros_node,
        test_flight_node
    ])
