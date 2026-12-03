from pathlib import Path
from shlex import quote
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def camera_ray_request(robot_description, world):
    robot = ET.fromstring(robot_description)

    def joint_origin(name):
        origin = robot.find(f"joint[@name='{name}']/origin")
        return tuple(map(float, origin.get('xyz').split()))

    # Link 2 stays horizontal and Gazebo merges the fixed camera mount into it.
    base_height = joint_origin('joint1')[2]
    tip = joint_origin('end_effector_joint')
    optical = joint_origin('d405_optical_joint')
    x, y, lens_z = (tip_axis + optical_axis for tip_axis, optical_axis in zip(tip, optical))
    target = ET.parse(world).find("world/model[@name='purple_target']")
    target_z = float(target.findtext('pose').split()[2])
    target_height = float(target.findtext('link/visual/geometry/cylinder/length'))
    spot_z = target_z + target_height / 2 - base_height
    ray_length = lens_z - spot_z
    material = 'material { diffuse { r: 1 a: 1 } emissive { r: 1 a: 1 } lighting: false }'

    def marker(marker_id, shape, z, size):
        return (
            'marker { ns: "camera_center_ray" parent: "two_link_arm::link2" '
            f'id: {marker_id} action: ADD_MODIFY type: {shape} '
            f'pose {{ position {{ x: {x} y: {y} z: {z} }} orientation {{ w: 1 }} }} '
            f'scale {{ x: {size[0]} y: {size[1]} z: {size[2]} }} {material} }}'
        )

    return ' '.join([
        marker(1, 'CYLINDER', (lens_z + spot_z) / 2, (0.005, 0.005, ray_length)),
        marker(2, 'SPHERE', spot_z, (0.012, 0.012, 0.012)),
    ])


def generate_launch_description():
    arm_share = Path(get_package_share_directory('two_link_arm'))
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    urdf = arm_share / 'urdf' / 'two_link_arm.urdf'
    world = arm_share / 'worlds' / 'arm_world.sdf'
    robot_description = urdf.read_text()
    spawn_arm = Node(
        package='ros_gz_sim',
        executable='create',
        parameters=[{'world': 'arm_world', 'file': str(urdf), 'name': 'two_link_arm'}],
        output='screen',
    )

    def draw_camera_ray(event, context):
        if event.returncode != 0 or context.is_shutdown:
            return []
        # Give Scene Broadcaster time to deliver link2 to the GUI. The GUI's
        # marker service does not add geometry to the sensor rendering scene.
        return [TimerAction(period=2.0, actions=[ExecuteProcess(
            cmd=['gz', 'service', '-s', '/marker_array', '--reqtype', 'gz.msgs.Marker_V',
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '10000',
                 '--req', camera_ray_request(robot_description, world)],
            output='screen',
        )])]

    return LaunchDescription([
        DeclareLaunchArgument(
            'gazebo_options', default_value='',
            description='Additional Gazebo arguments, such as -s --headless-rendering.',
        ),
        DeclareLaunchArgument(
            'show_camera_ray', default_value='true',
            description='Draw the camera center ray in the Gazebo GUI.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r ', LaunchConfiguration('gazebo_options'), ' ', quote(str(world))],
            }.items(),
        ),
        RegisterEventHandler(
            OnProcessExit(target_action=spawn_arm, on_exit=draw_camera_ray),
            condition=IfCondition(LaunchConfiguration('show_camera_ray')),
        ),
        spawn_arm,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': str(arm_share / 'config' / 'bridge.yaml')}],
            output='screen',
        ),
    ])
