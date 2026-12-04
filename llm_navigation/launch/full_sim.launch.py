"""Compose the existing simulation and navigation launches without modifying them."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    launch_dir = Path(get_package_share_directory('gazebo_sim')) / 'launch'
    timeout = ParameterValue(LaunchConfiguration('startup_timeout'), value_type=float)

    def include(filename):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_dir / filename)))

    def check(stage):
        return Node(
            package='llm_navigation', executable='startup_check',
            name=f'wait_for_{stage}', output='screen',
            parameters=[{'use_sim_time': True, 'stage': stage, 'timeout_sec': timeout}],
            remappings=[('/tf', '/robot1/tf'), ('/tf_static', '/robot1/tf_static')],
        )

    simulation = include('launch.py')
    navigation = include('go2_nav.launch.py')
    wait_slam = check('slam')
    wait_nav = check('navigation')

    def after_slam(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='SLAM readiness check failed'))]
        return [LogInfo(msg='[startup] Map and TF ready; launching Nav2.'), navigation, wait_nav]

    def after_nav(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Nav2 or walking initialization failed'))]
        return [LogInfo(msg='[startup] READY: Nav2 active and walking command accepted.')]

    return LaunchDescription([
        DeclareLaunchArgument('startup_timeout', default_value='180.0',
                              description='Wall-clock timeout in seconds for each startup stage'),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        RegisterEventHandler(OnProcessExit(target_action=wait_slam, on_exit=after_slam)),
        RegisterEventHandler(OnProcessExit(target_action=wait_nav, on_exit=after_nav)),
        simulation,
        wait_slam,
    ])
