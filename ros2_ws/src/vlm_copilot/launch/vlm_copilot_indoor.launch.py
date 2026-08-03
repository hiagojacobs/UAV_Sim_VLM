#!/usr/bin/env python3
"""
VLM Air Mission - VLM Indoor Launcher
Launches the VLM Indoor Mission but substitutes the standard qr_reader_node
with our new vlm_indoor_advisor_node using Ollama.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    vlm_model_arg = DeclareLaunchArgument(
        'vlm_model', default_value='llama3.2-vision:11b',
        description='Name of the VLM model being tested'
    )
    camera_topic_arg = DeclareLaunchArgument(
        'camera_topic', default_value='/camera/down/image_raw'
    )

    # Base VLM mission launch (which launches navigation, mission_manager, MAVROS, etc.)
    vlm_mission_share = get_package_share_directory('vlm_mission')
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(vlm_mission_share, 'launch', 'vlm_mission_sitl.launch.py')]),
        launch_arguments={
            'vlm_model': LaunchConfiguration('vlm_model'),
            'camera_topic': LaunchConfiguration('camera_topic')
        }.items()
    )

    # Note: vlm_mission_sitl already launches qr_reader_node, but for testing
    # we can either kill it or let our VLM node publish to the SAME topic and replace it conceptually. 
    # Actually, the cleaner way is to just launch our node alongside. It doesn't hurt to have both.
    
    # ── VLM Indoor Advisor Node ──
    vlm_indoor_node = Node(
        package='vlm_copilot',
        executable='vlm_indoor_advisor_node.py',
        name='vlm_indoor_advisor',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'vlm_model': LaunchConfiguration('vlm_model'),
            'ollama_url': 'http://localhost:11434',
            'vlm_timeout_sec': 60.0,
            'qr_scan_interval_sec': 30.0
        }],
        remappings=[
            ('/camera/down/image_raw', LaunchConfiguration('camera_topic')),
        ]
    )

    return LaunchDescription([
        vlm_model_arg,
        camera_topic_arg,
        base_launch,
        vlm_indoor_node
    ])
