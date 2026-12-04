"""ZH: 组合官方仿真、小组导航和视觉，按数据就绪事件启动任务。
EN: Compose upstream simulation and team navigation/vision, then gate mission startup on data.
"""

import importlib.util
import math
import os
from pathlib import Path
import shlex
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from group7_bringup.policy import boolean, positive, workspace_path, world_path


DEFAULTS = {
    'workspace': os.environ.get('GROUP7_WS', ''),
    'world_file': '', 'gui': 'true', 'rviz': 'false', 'software_render': 'true',
    'lidar_fallback': 'auto', 'startup_timeout_s': '600.0',
    'x': '0.0', 'y': '0.0', 'z': '0.0', 'yaw': '0.0',
    'max_fps': '3', 'threads': '2', 'vision_mode': 'depth', 'target_response': 'hold',
    'require_recording_ack': 'true', 'goal_timeout_s': '600.0',
    'mission_timeout_s': '3600.0', 'require_vision': 'true',
    'start_platform': 'true', 'start_vision': 'true', 'start_mission': 'true',
    # ZH: 默认 slam 保持原有建图行为；其余模式使用已保存地图的对比试验。
    # EN: Default slam keeps the mapping behaviour; other values run saved-map trials.
    'localisation': 'slam', 'trial_map': '', 'pose_graph': '',
}
LOCALISATION_MODES = ('slam', 'pf', 'odom', 'slam_localisation')
OPTIONS = {
    'platform': ('world_file', 'gui', 'rviz', 'software_render', 'lidar_fallback',
                 'startup_timeout_s', 'x', 'y', 'z', 'yaw',
                 'localisation', 'trial_map', 'pose_graph'),
    'vision': ('max_fps', 'threads', 'vision_mode'),
    'mission': ('startup_timeout_s', 'target_response', 'require_recording_ack',
                'goal_timeout_s', 'mission_timeout_s', 'require_vision'),
}


def value(context, name):
    return LaunchConfiguration(name).perform(context)


def share(package):
    return Path(get_package_share_directory(package))


def include(package, filename, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share(package) / 'launch' / filename)),
        launch_arguments={name: str(option) for name, option in arguments.items()}.items())


def stop_launch(reason):
    return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]


def critical_exit(event, context):
    if context.is_shutdown:
        return []
    return stop_launch('ZH: 必要进程退出，停止本次启动。 EN: Required process exited: '
                       + str(event.returncode))


def critical(action):
    return [RegisterEventHandler(OnProcessExit(target_action=action, on_exit=critical_exit)), action]


def gate(mode, timeout, on_ready, *, require_vision=True, allow_fallback=False,
         gz_topic='', on_fallback=None):
    """ZH: 检查成功后才执行后续动作；超时或失败关闭本次启动。
    EN: Run later actions only after successful checks; fail this launch on timeout/error.
    """
    arguments = ['--mode', mode, '--timeout', str(timeout),
                 '--require-vision', str(require_vision).lower(),
                 '--allow-fallback', str(allow_fallback).lower()]
    if gz_topic:
        arguments.extend(['--gz-topic', gz_topic])
    probe = Node(
        package='group7_bringup', executable='wait_ready', name='group7_ready_' + mode,
        arguments=arguments,
        parameters=[{'use_sim_time': True}], output='screen')

    def exited(event, context):
        if context.is_shutdown:
            return []
        if event.returncode == 0:
            return on_ready()
        if event.returncode == 10 and on_fallback is not None:
            return on_fallback()
        return stop_launch('ZH: 就绪检查失败，未继续启动。 EN: Readiness gate failed: ' + mode)

    return [RegisterEventHandler(OnProcessExit(target_action=probe, on_exit=exited)), probe]


def check_environment(root):
    if (os.environ.get('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp' or
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise RuntimeError('ZH: 请先 source ./group7_env.sh。 EN: Source the shared group7_env.sh first.')
    dds = Path(os.environ.get('GROUP7_CYCLONE_XML', root / 'cyclonedds_group7.xml')).resolve()
    if os.environ.get('CYCLONEDDS_URI') != 'file://' + str(dds):
        raise RuntimeError('ZH: 主机和 Docker 的 DDS 文件不一致。 EN: Host/Docker DDS files must match.')


def check_navigation_configuration():
    import yaml
    path = share('meg_navigation') / 'config/nav2_tb4_astar.yaml'
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    timeout = float(config['bt_navigator']['ros__parameters'].get('default_server_timeout', 20))
    if not math.isfinite(timeout) or timeout < 1000:
        raise RuntimeError(
            f'ZH: 当前安装的 BT 超时是 {timeout} ms，未使用此前跑通的 2000 ms 配置；'
            f'请先检查并重新构建 meg_navigation。 EN: Check the previously validated BT timeout: {path}')
    return LogInfo(msg=f'ZH: 保留现有导航参数。 EN: Existing BT action timeout: {timeout} ms')


def start_platform(context):
    # ZH: 保留总入口的 RViz 选择。 EN: Retain the requested RViz setting.
    _group7_requested_rviz = boolean(value(context, 'rviz'))
    root = workspace_path(value(context, 'workspace'))
    check_environment(root)
    world_file, world_name = world_path(root, value(context, 'world_file'))
    timeout = positive(value(context, 'startup_timeout_s'))
    gui = boolean(value(context, 'gui'))
    software = boolean(value(context, 'software_render'))
    lidar_fallback = value(context, 'lidar_fallback')
    if lidar_fallback not in ('auto', 'off'):
        raise ValueError('lidar_fallback must be auto or off')
    pose = {name: value(context, name) for name in ('x', 'y', 'z', 'yaw')}
    if not all(math.isfinite(float(number)) for number in pose.values()):
        raise ValueError('Spawn coordinates must be finite')
    localisation = value(context, 'localisation')
    if localisation not in LOCALISATION_MODES:
        raise ValueError('localisation must be one of ' + ', '.join(LOCALISATION_MODES))
    trial_map = value(context, 'trial_map')
    pose_graph = value(context, 'pose_graph')
    tb4 = share('turtlebot4_gz_bringup')
    resources = [str(world_file.parent), str(tb4 / 'worlds')]
    for package in ('irobot_create_gz_bringup',):
        resources.append(str(share(package) / 'worlds'))
    for package in ('turtlebot4_description', 'irobot_create_description'):
        resources.append(str(share(package).parent))
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resources.append(os.environ['GZ_SIM_RESOURCE_PATH'])
    gz_args = '-r -v 3 ' + shlex.quote(str(world_file))
    gui_plugin_paths = []
    if gui:
        gz_args += ' --gui-config ' + shlex.quote(str(tb4 / 'gui/standard/gui.config'))
        for package in ('turtlebot4_gz_gui_plugins', 'irobot_create_gz_plugins'):
            gui_plugin_paths.append(str(share(package) / 'lib'))
        if os.environ.get('GZ_GUI_PLUGIN_PATH'):
            gui_plugin_paths.append(os.environ['GZ_GUI_PLUGIN_PATH'])
    else:
        gz_args += ' -s'
    gazebo = include('ros_gz_sim', 'gz_sim.launch.py',
                     {'gz_args': gz_args, 'gz_version': '8', 'on_exit_shutdown': 'true'})
    # ZH: 世界名称与文件路径分别传递，避免用文件路径拼出错误的传感器话题。
    # EN: Keep world name distinct from file path to avoid incorrect sensor topic names.
    spawn = include('turtlebot4_gz_bringup', 'turtlebot4_spawn.launch.py', {
        'world': world_name, 'model': 'standard', 'namespace': '', 'use_sim_time': 'true',
        'slam': 'false', 'localization': 'false', 'nav2': 'false', 'rviz': 'false', **pose})
    gz_clock = f'/world/{world_name}/clock'
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge',
                 name='group7_clock_bridge',
                 arguments=[gz_clock + '@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                 remappings=[(gz_clock, '/clock')], output='screen')

    def start_mapping_navigation():
        if localisation == 'slam':
            actions = [
                LogInfo(msg='ZH: 传感器已就绪，启动 SLAM 和 Nav2。 EN: Sensors ready; starting SLAM/Nav2.'),
                include('localisation_mapping', 'slam_mapping.launch.py',
                        {'use_sim_time': 'true', 'rviz': 'false'}),
            ]
        else:
            # ZH: 试验模式不启动建图 SLAM，由所选定位方式唯一发布 map→odom。
            # EN: Trial modes skip mapping SLAM; the chosen arm is the only map->odom publisher.
            # The spawn pose is the start pose, which holds when the map frame is the world frame.
            trial = {'arm': localisation, 'use_sim_time': 'true',
                     'initial_pose_x': pose['x'], 'initial_pose_y': pose['y'],
                     'initial_pose_yaw': pose['yaw']}
            if trial_map:
                trial['map'] = trial_map
            if pose_graph:
                trial['pose_graph'] = pose_graph
            actions = [
                LogInfo(msg='ZH: 传感器已就绪，启动已保存地图试验 ' + localisation +
                        '。 EN: Sensors ready; starting saved-map trial: ' + localisation),
                include('localisation_mapping', 'trial_localisation.launch.py', trial),
            ]
        actions.append(include('meg_navigation', 'navigation.launch.py',
                               {'use_sim_time': 'true', 'start_mission': 'false'}))
        if _group7_requested_rviz:
            actions.append(Node(package='rviz2', executable='rviz2', name='group7_rviz',
                                parameters=[{'use_sim_time': True}], output='screen'))
        return actions

    gz_scan = f'/world/{world_name}/model/turtlebot4/link/rplidar_link/sensor/rplidar/scan'

    def add_lidar_bridge():
        bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                      name='group7_lidar_fallback_bridge',
                      arguments=[gz_scan + '@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
                      remappings=[(gz_scan, '/scan')], parameters=[{'use_sim_time': True}], output='screen')
        return critical(bridge) + gate('sim', timeout, start_mapping_navigation)

    actions = [
        check_navigation_configuration(),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(resources)),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1' if software else '0'),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        SetLaunchConfiguration('world', world_name), SetLaunchConfiguration('model', 'standard'),
    ]
    if gui_plugin_paths:
        actions.append(SetEnvironmentVariable('GZ_GUI_PLUGIN_PATH', os.pathsep.join(gui_plugin_paths)))
    return actions + [gazebo, *critical(clock), spawn] + gate(
        'scan_probe', timeout, start_mapping_navigation,
        allow_fallback=lidar_fallback == 'auto', gz_topic=gz_scan, on_fallback=add_lidar_bridge)


def start_vision(context):
    root = workspace_path(value(context, 'workspace'))
    check_environment(root)
    from group7_bringup.docker_vision import positive_integer
    fps = positive_integer(value(context, 'max_fps'))
    threads = positive_integer(value(context, 'threads'))
    process = ExecuteProcess(
        cmd=[sys.executable, '-m', 'group7_bringup.docker_vision',
             '--workspace', str(root), '--share', str(share('group7_bringup')),
             '--max-fps', str(fps), '--threads', str(threads),
             '--vision-mode', value(context, 'vision_mode')],
        output='screen', sigterm_timeout='40', sigkill_timeout='5')
    # ZH: Docker 监管程序不是 ROS 节点，不向它注入 ROS 专用参数。
    # EN: The Docker supervisor is not a ROS node and must not receive ROS-only arguments.
    return critical(process)


def start_mission(context):
    root = workspace_path(value(context, 'workspace'))
    check_environment(root)
    spec = importlib.util.find_spec('meg_navigation.mission')
    source = Path(spec.origin).read_text(encoding='utf-8') if spec and spec.origin else ''
    if 'TARGET_HOLD' not in source or 'on_approach_request' not in source:
        raise RuntimeError('ZH: 请先安装并构建新版告警任务管理器。 EN: Build the updated hold mission manager first.')
    target_response = value(context, 'target_response')
    if target_response not in ('hold', 'approach'):
        raise ValueError('target_response must be hold or approach')
    mission = Node(package='meg_navigation', executable='rescue_mission',
                   name='meg_rescue_mission', output='screen', parameters=[{
                       'use_sim_time': True, 'target_response': target_response,
                       'require_recording_ack': boolean(value(context, 'require_recording_ack')),
                       'goal_timeout_s': positive(value(context, 'goal_timeout_s')),
                       'mission_timeout_s': positive(value(context, 'mission_timeout_s')),
                   }])
    return gate('mission', positive(value(context, 'startup_timeout_s')),
                lambda: [LogInfo(msg='ZH: 全部数据已就绪，开始搜寻。 EN: All inputs ready; starting search.'),
                         *critical(mission)],
                require_vision=boolean(value(context, 'require_vision')))


def start_rescue(context):
    actions = []
    for mode in ('platform', 'vision', 'mission'):
        if boolean(value(context, 'start_' + mode)):
            arguments = {key: value(context, key) for key in ('workspace', *OPTIONS[mode])}
            actions.append(GroupAction(actions=[include('group7_bringup', mode + '.launch.py', arguments)],
                                       scoped=False))
    if not actions:
        raise ValueError('At least one start_* option must be true')
    return actions


def description(mode):
    """ZH: 四个宿主机入口共用相同参数默认值。 EN: Share defaults across four host entry points."""
    if mode == 'rescue':
        names = list(DEFAULTS)
    else:
        names = ['workspace', *OPTIONS[mode]]
    choices = {'vision_mode': ['depth', 'mlp'], 'localisation': list(LOCALISATION_MODES)}
    declarations = [DeclareLaunchArgument(name, default_value=DEFAULTS[name],
                                          choices=choices.get(name))
                    for name in names]
    function = {'platform': start_platform, 'vision': start_vision,
                'mission': start_mission, 'rescue': start_rescue}[mode]
    return LaunchDescription([*declarations, OpaqueFunction(function=function)])
