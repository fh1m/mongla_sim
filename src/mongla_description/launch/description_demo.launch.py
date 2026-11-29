"""Vehicle-only joint animation; no MAVLink, firmware, or physical devices."""
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def preview_nodes(context, share):
    review = LaunchConfiguration('private_review_urdf').perform(context)
    if review:
        path = Path(review).resolve()
        if not path.is_relative_to(Path.cwd() / '.local'):
            raise ValueError('Start private CAD review from the workspace and keep it under .local')
        urdf = path.read_text(encoding='utf-8')
    else:
        urdf = xacro.process(str(share / 'urdf/mongla.urdf.xacro'))
    with (share / 'model/vehicle.yaml').open() as source:
        stations = yaml.safe_load(source)['stations']
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace='mongla_preview', parameters=[{'robot_description': urdf}]),
        Node(package='mongla_description', executable='rotor_demo.py',
             namespace='mongla_preview', parameters=[{'joints': [f'{s}_spin' for s in stations]}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/description.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('mongla_description'))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('private_review_urdf', default_value='',
                              description='Optional local visual-only CAD review under .local'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '173'),
        OpaqueFunction(function=preview_nodes, args=[share]),
    ])
