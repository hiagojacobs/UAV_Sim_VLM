#!/usr/bin/env python3
"""
vlm_debug.launch.py — Launcher standalone para el nodo de debug VLM.

Lanzar en paralelo con vlm_copilot_indoor.launch.py:

  Terminal 1:
    ros2 launch vlm_copilot vlm_copilot_indoor.launch.py vlm_model:=llama3.2-vision:11b

  Terminal 2:
    ros2 launch vlm_copilot vlm_debug.launch.py mode:=real

  O en modo mock (sin Ollama):
    ros2 launch vlm_copilot vlm_debug.launch.py mode:=mock
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value="real",
        description="Modo del nodo: 'mock' (detecciones sintéticas) | 'real' (outputs del VLM advisor)",
    )
    cam_arg = DeclareLaunchArgument(
        "camera_topic",
        default_value="/camera/down/image_raw",
        description="Tópico de cámara a subscribir",
    )
    rate_arg = DeclareLaunchArgument(
        "debug_rate_hz",
        default_value="4.0",
        description="Frecuencia de publicación de imágenes anotadas (Hz)",
    )

    debug_node = Node(
        package="vlm_copilot",
        executable="vlm_debug_node.py",
        name="vlm_debug",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "mode":             LaunchConfiguration("mode"),
            "camera_topic":     LaunchConfiguration("camera_topic"),
            "debug_rate_hz":    LaunchConfiguration("debug_rate_hz"),
            "frame_id":         "map",
            "marker_lifetime_s": 3.0,
        }],
    )

    return LaunchDescription([
        mode_arg,
        cam_arg,
        rate_arg,
        debug_node,
    ])
