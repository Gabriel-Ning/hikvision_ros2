"""Launch the Hikrobot driver from a selected ROS parameter file."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution([
        FindPackageShare('hik_camera'), 'config', 'multi_camera.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=default_config,
            description='Absolute path to a hik_camera ROS parameter YAML file'),
        DeclareLaunchArgument(
            'validate_only', default_value='false',
            description='Validate configuration and exit without opening hardware'),
        Node(
            package='hik_camera',
            executable='hik_camera_node',
            name='hik_camera_node',
            output='screen',
            parameters=[
                LaunchConfiguration('config_file'),
                {'validate_only': LaunchConfiguration('validate_only')},
            ],
        ),
    ])
