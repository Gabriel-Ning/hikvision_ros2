"""8× Hikrobot episode recording — config: config/hik_8cam_record.yaml."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('episode_recorder')
    config = PathJoinSubstitution([pkg_share, 'config', 'hik_8cam_record.yaml'])

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg_share, 'launch', 'recorder.launch.py'])
            ),
            launch_arguments={'params_file': config}.items(),
        ),
    ])
