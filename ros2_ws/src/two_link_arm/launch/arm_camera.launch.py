from pathlib import Path
from shlex import quote

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arm_share = Path(get_package_share_directory('two_link_arm'))
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    urdf = arm_share / 'urdf' / 'two_link_arm.urdf'
    world = arm_share / 'worlds' / 'arm_world.sdf'

    return LaunchDescription([
        DeclareLaunchArgument(
            'gazebo_options', default_value='',
            description='Additional Gazebo arguments, such as -s --headless-rendering.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r ', LaunchConfiguration('gazebo_options'), ' ', quote(str(world))],
            }.items(),
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            parameters=[{'world': 'arm_world', 'file': str(urdf), 'name': 'two_link_arm'}],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf.read_text(), 'use_sim_time': True}],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': str(arm_share / 'config' / 'bridge.yaml')}],
            output='screen',
        ),
    ])
