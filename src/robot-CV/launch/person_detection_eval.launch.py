"""Stationary simulation with independent truth and optional depth estimates."""
import os
import sys
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from person_models import get_model_path, model_catalog


def setup(context):
    root = ROOT
    case_id = LaunchConfiguration('case').perform(context)
    phase = LaunchConfiguration('phase').perform(context)
    track = LaunchConfiguration('tracking').perform(context) == 'true'
    follow = LaunchConfiguration('follow_sim').perform(context) == 'true'
    use_depth = LaunchConfiguration('tracking_depth').perform(context)
    if track and phase != '3':
        raise ValueError('Tracking uses the Phase 3 RGB-D scene')
    model_path = get_model_path(LaunchConfiguration('model').perform(context))
    if follow and (case_id != 'person_2m' or phase != '3' or not track or use_depth != 'true'):
        raise ValueError('Follow simulation requires case:=person_2m phase:=3 tracking:=true tracking_depth:=true')
    generated = (root / 'downloads/phase6/generated' if follow else
                 root / f'downloads/phase{phase}/generated' / case_id)
    description = (generated / 'robot.urdf').read_text()
    camera = '/world/person_eval/model/turtlebot4/link/oakd_rgb_camera_frame/sensor/rgbd_camera/'
    lidar = '/world/person_eval/model/turtlebot4/link/rplidar_link/sensor/rplidar/scan'
    additional_bridges = ['/evaluation/semantic/labels_map@sensor_msgs/msg/Image[gz.msgs.Image']
    additional_remaps = []
    if follow:
        additional_bridges = [
            '/phase6/gz_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/phase6/gz_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/phase6/gz_odom_tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/model/turtlebot4/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
        ]
        additional_remaps = [('/phase6/gz_cmd_vel', '/phase6/sim_cmd_vel'),
                             ('/phase6/gz_odom', '/odom'), ('/phase6/gz_odom_tf', '/tf'),
                             ('/model/turtlebot4/pose', '/phase6/robot_truth')]
    detector_params = {'detection.model_path': str(model_path)}
    adapter_args = []
    if track:
        from person_tracking import LOW_SCORE
        detector_params['detection.threshold'] = LOW_SCORE
        adapter_args = ['--ros-args', '-p', f'minimum_score:={LOW_SCORE}']
    actions = [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', ':'.join([
            str(Path(share('turtlebot4_description')).parent),
            str(Path(share('irobot_create_description')).parent), str(root / 'downloads/phase2')])),
        SetEnvironmentVariable('GZ_PARTITION', f'tb4_research_phase{phase}_' + case_id),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('ros_gz_sim'), 'launch/gz_sim.launch.py')),
                                 launch_arguments={'gz_args': '-r -s --render-engine-server ogre2 ' + str(generated / 'world.sdf')}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher', parameters=[{'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', 'person_eval', '-name', 'turtlebot4', '-z', '0.01', '-topic', 'robot_description']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sensor_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        camera + 'image@sensor_msgs/msg/Image[gz.msgs.Image',
                        camera + 'depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                        camera + 'camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                        lidar + '@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                        *additional_bridges],
             remappings=[(camera + 'image', '/oakd/rgb/preview/image_raw'),
                         (camera + 'depth_image', '/oakd/rgb/preview/depth'),
                         (camera + 'camera_info', '/oakd/rgb/preview/camera_info'),
                         (lidar, '/scan'), *additional_remaps]),
        Node(package='yolo_ros', executable='yolo_node', name='yolo_node', namespace='yolo',
             parameters=[str(root / 'config/person_detection.yaml'), detector_params]),
        ExecuteProcess(cmd=['python3', str(root / 'scripts/person_detection_adapter.py'), *adapter_args], output='screen'),
    ]
    if not follow:
        actions.append(ExecuteProcess(cmd=['python3', str(root / 'scripts/drive_virtual_people.py'),
                                           case_id, '--phase', phase], output='screen'))
    if phase == '3':
        actions.append(ExecuteProcess(cmd=['python3', str(root / 'scripts/person_depth_node.py')], output='screen'))
    if track:
        timing_args = ['-p', 'input_timeout_s:=2.25', '-p', 'depth_wait_s:=0.35'] if follow else []
        actions.append(ExecuteProcess(cmd=['python3', str(root / 'scripts/person_tracking_node.py'),
                                           '--ros-args', '-p', f'use_depth:={use_depth}', *timing_args],
                                      output='screen'))
    if follow:
        actions.extend(follow_navigation(root, generated))
    return actions


def follow_navigation(root, generated):
    params = str(root / 'config/phase6_nav2.yaml')
    sim_time = {'use_sim_time': True}
    follow_guard = ExecuteProcess(cmd=['python3', str(root / 'scripts/person_follow_sim.py'),
                                       '--ros-args', '-p', 'use_sim_time:=true'], output='screen')
    return [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='follow_scene_bridge',
             arguments=['/world/person_eval/set_pose@ros_gz_interfaces/srv/SetEntityPose']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[sim_time, {'yaml_filename': str(generated / 'map.yaml')}]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             parameters=[params, sim_time], remappings=[('cmd_vel', '/phase6/nav_cmd_vel')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             parameters=[params, sim_time]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=[params, sim_time,
                         {'default_nav_to_pose_bt_xml': str(generated / 'follow_point.xml')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             parameters=[sim_time, {'autostart': True, 'node_names': [
                 'map_server', 'planner_server', 'controller_server', 'bt_navigator']}]),
        RegisterEventHandler(OnProcessExit(target_action=follow_guard,
                                           on_exit=[EmitEvent(event=Shutdown(reason='Follow guard exited'))])),
        follow_guard,
    ]


def generate_launch_description():
    catalog = model_catalog()
    return LaunchDescription([DeclareLaunchArgument('case', default_value='single_front'),
                              DeclareLaunchArgument('phase', default_value='2', choices=['2', '3']),
                              DeclareLaunchArgument('model', default_value=catalog['default_model'],
                                                    choices=list(catalog['models'])),
                              DeclareLaunchArgument('tracking', default_value='false', choices=['false', 'true']),
                              DeclareLaunchArgument('tracking_depth', default_value='true', choices=['false', 'true']),
                              DeclareLaunchArgument('follow_sim', default_value='false', choices=['false', 'true']),
                              OpaqueFunction(function=setup)])
