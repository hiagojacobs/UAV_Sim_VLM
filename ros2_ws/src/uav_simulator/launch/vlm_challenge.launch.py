"""
VLM Air Challenge Launcher

Launches PX4 SITL + Gazebo with a specific VLM challenge world.
Wraps scripts/launch_vlm.sh with the appropriate world_mode argument.

Available challenges:
  - arena    : Main VLM arena with street grid, QR navigation and targets.
               Spawn at landing pad H (-10.5, -6).
  - challenge: Arena with moving gate obstacles.
               Spawn at (-3, 0, 1.0).
  - moving   : Arena with a moving landing pad.
               Spawn at (-3, 0, 1.0).
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_uav_simulator = FindPackageShare('uav_simulator')

    vehicle_arg = DeclareLaunchArgument(
        'vehicle',
        default_value='x500_vlm',
        description='Vehicle model to spawn (e.g. x500_vlm)',
    )

    challenge_arg = DeclareLaunchArgument(
        'challenge',
        default_value='arena',
        description='Challenge to load: arena | challenge | moving',
    )

    launch_script = PathJoinSubstitution([
        pkg_uav_simulator, 'scripts', 'launch_vlm.sh'
    ])

    return LaunchDescription([
        vehicle_arg,
        challenge_arg,
        ExecuteProcess(
            cmd=[
                'bash', launch_script,
                LaunchConfiguration('vehicle'),
                LaunchConfiguration('challenge'),
            ],
            output='screen',
        ),
    ])
