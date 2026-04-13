#!/usr/bin/env python3
"""
VLM Air - Digital Twin / RViz Monitor Launcher

Launches the visualization and monitoring tools:
- digital_twin_node: publishes RViz markers (path, setpoint, arena, state text)
- RViz2: 3D visualization of drone pose, path, targets, arena bounds

Usage modes:

  # Monitor only (RViz): run alongside any mission launch (SITL, HITL, or Real)
  ros2 launch vlm_mission vlm_twin_monitor.launch.py

  # Digital Twin (sync real drone pose to Gazebo model)
  ros2 launch vlm_mission vlm_twin_monitor.launch.py sync_gazebo:=true

  # Without RViz (just the marker publisher node)
  ros2 launch vlm_mission vlm_twin_monitor.launch.py launch_rviz:=false
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition


def generate_launch_description():
    pkg_share = get_package_share_directory('vlm_mission')
    rviz_config = os.path.join(pkg_share, 'config', 'vlm_rviz.rviz')

    sync_gazebo_arg = DeclareLaunchArgument(
        'sync_gazebo', default_value='false',
        description='Sync drone pose to Gazebo model (digital twin mode)'
    )

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz', default_value='true',
        description='Launch RViz2 for visualization'
    )

    pose_topic_arg = DeclareLaunchArgument(
        'pose_topic', default_value='/mavros/local_position/pose',
        description='Drone pose topic to visualize'
    )

    arena_x_min_arg = DeclareLaunchArgument('arena_x_min', default_value='-12.0')
    arena_x_max_arg = DeclareLaunchArgument('arena_x_max', default_value='12.0')
    arena_y_min_arg = DeclareLaunchArgument('arena_y_min', default_value='-12.0')
    arena_y_max_arg = DeclareLaunchArgument('arena_y_max', default_value='16.0')

    twin_node = Node(
        package='vlm_mission',
        executable='digital_twin_node.py',
        name='digital_twin',
        output='screen',
        parameters=[{
            'pose_topic': LaunchConfiguration('pose_topic'),
            'sync_gazebo': LaunchConfiguration('sync_gazebo'),
            'publish_rate': 5.0,
            'max_path_points': 2000,
            'arena_x_min': LaunchConfiguration('arena_x_min'),
            'arena_x_max': LaunchConfiguration('arena_x_max'),
            'arena_y_min': LaunchConfiguration('arena_y_min'),
            'arena_y_max': LaunchConfiguration('arena_y_max'),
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
        sync_gazebo_arg,
        launch_rviz_arg,
        pose_topic_arg,
        arena_x_min_arg,
        arena_x_max_arg,
        arena_y_min_arg,
        arena_y_max_arg,
        twin_node,
        rviz_node,
    ])
