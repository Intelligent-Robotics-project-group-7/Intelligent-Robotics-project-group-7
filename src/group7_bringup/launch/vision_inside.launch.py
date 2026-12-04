"""ZH: 在现有视觉容器内同时运行感知与 map 目标交接。
EN: Run perception and map target handoff inside the existing perception image.
"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    EmitEvent,
    LogInfo,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import sys


def exited(event, context):
    if context.is_shutdown:
        return []
    reason = 'ZH: 视觉子进程退出。 EN: Perception subprocess exited: ' + str(event.returncode)
    return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]


def start(context):
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource('/group7_vision_tools/perception_only.launch.py'),
        launch_arguments={**{name: LaunchConfiguration(name) for name in
                             ('cv_dir', 'max_fps', 'threads', 'vision_mode')},
                          'tracking': 'true', 'model': 'yolo26n'}.items())
    automatic = ExecuteProcess(
        cmd=[sys.executable, '/group7_vision_tools/auto_rescue_target.py',
             '--ros-args', '-p', 'use_sim_time:=true', '-p', 'publish_to_mission:=true'],
        output='screen')
    return [RegisterEventHandler(OnProcessExit(on_exit=exited)), perception, automatic]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cv_dir', default_value='/workspace'),
        DeclareLaunchArgument('max_fps', default_value='3'),
        DeclareLaunchArgument('threads', default_value='2'),
        DeclareLaunchArgument('vision_mode', default_value='depth', choices=['depth', 'mlp']),
        OpaqueFunction(function=start),
    ])
