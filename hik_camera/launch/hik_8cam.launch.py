"""8× Hikrobot GigE: PTP + Action Command @ 60 Hz (production, headless)."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('hik_camera')
    config = PathJoinSubstitution([pkg_share, 'config', 'hik_8cam.yaml'])

    return LaunchDescription([
        Node(
            package='hik_camera',
            executable='hik_camera_node',
            name='hik_camera_node',
            output='screen',
            parameters=[config],
        ),
    ])
