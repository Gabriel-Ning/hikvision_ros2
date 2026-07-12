"""Headless launch: EpisodeRecorder lifecycle node auto-configure + auto-activate."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
import lifecycle_msgs.msg


def _launch_setup(context, *args, **kwargs):
    params_file = LaunchConfiguration('params_file').perform(context)
    parameters = [params_file]

    overrides = {}
    for key in ('root_dir', 'experiment_name', 'task'):
        value = LaunchConfiguration(key).perform(context)
        if value:
            overrides[key] = value
    if overrides:
        parameters.append(overrides)

    recorder = LifecycleNode(
        package='episode_recorder',
        executable='episode_recorder_node',
        name='episode_recorder',
        namespace=LaunchConfiguration('recorder_ns').perform(context),
        output='screen',
        parameters=parameters,
    )

    configure_on_start = RegisterEventHandler(
        OnProcessStart(
            target_action=recorder,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(recorder),
                        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
                    )
                )
            ],
        )
    )

    activate_after_configure = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=recorder,
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(recorder),
                        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    return [recorder, configure_on_start, activate_after_configure]


def generate_launch_description():
    default_params = PathJoinSubstitution(
        [FindPackageShare('episode_recorder'), 'config', 'default_config.yaml']
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='YAML with episode_recorder parameters (topics, storage_id, etc.)',
        ),
        DeclareLaunchArgument(
            'root_dir',
            default_value='',
            description='Override root_dir from params_file (optional)',
        ),
        DeclareLaunchArgument(
            'experiment_name',
            default_value='',
            description='Override experiment_name from params_file (optional)',
        ),
        DeclareLaunchArgument(
            'task',
            default_value='',
            description='Override task from params_file (optional)',
        ),
        DeclareLaunchArgument(
            'recorder_ns',
            default_value='',
            description='Namespace for recorder node (optional)',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
