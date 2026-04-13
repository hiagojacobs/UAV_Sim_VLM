from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    pkg_uav_simulator = FindPackageShare('uav_simulator')
    
    # Arguments
    vehicle_arg = DeclareLaunchArgument(
        'vehicle', default_value='x500_vlm',
        description='Vehicle model to spawn'
    )
    
    world_mode_arg = DeclareLaunchArgument(
        'world_mode', default_value='arena',
        description='World mode: arena | challenge | moving | outdoor | race'
    )

    drone_config_arg = DeclareLaunchArgument(
        'drone_config', default_value='vlm_drone',
        description='PX4 parameter file: vlm_drone (vision) | vlm_drone_gps (GPS)'
    )

    no_target_qrs_arg = DeclareLaunchArgument(
        'no_target_qrs', default_value='false',
        description='Remove target QR codes (qr_t1..t4) after sim loads to test proximity fallback'
    )

    launch_script = PathJoinSubstitution([
        pkg_uav_simulator, 'scripts', 'launch_vlm.sh'
    ])

    return LaunchDescription([
        vehicle_arg,
        world_mode_arg,
        drone_config_arg,
        no_target_qrs_arg,
        ExecuteProcess(
            cmd=['bash', launch_script, 
                 LaunchConfiguration('vehicle'), 
                 LaunchConfiguration('world_mode'),
                 LaunchConfiguration('drone_config'),
                 LaunchConfiguration('no_target_qrs')],
            output='screen'
        )
    ])
