from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_uav_simulator = FindPackageShare('uav_simulator')
    
    # Arguments
    vehicle_arg = DeclareLaunchArgument(
        'vehicle', default_value='x500_vlm',
        description='Vehicle model to spawn'
    )
    
    phase_arg = DeclareLaunchArgument(
        'phase', default_value='phase1',
        description='Petrobras Phase: phase1, phase2, phase3, phase4'
    )

    launch_script = PathJoinSubstitution([
        pkg_uav_simulator, 'scripts', 'launch_petrobras.sh'
    ])

    return LaunchDescription([
        vehicle_arg,
        phase_arg,
        ExecuteProcess(
            cmd=['bash', launch_script, 
                 LaunchConfiguration('vehicle'), 
                 LaunchConfiguration('phase')],
            output='screen'
        )
    ])
