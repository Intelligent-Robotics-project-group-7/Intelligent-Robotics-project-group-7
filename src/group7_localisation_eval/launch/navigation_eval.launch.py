"""ZH: 固定路点实验的 Nav2 栈，不启动回充或自动任务节点。
EN: Nav2 for fixed waypoint trials without docking or autonomous mission nodes.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter, SetRemap


def generate_launch_description():
    """ZH: 保留规划、控制、恢复和碰撞监测，所有实验组使用相同连接。
    EN: Retain planning, control, recovery and collision monitoring with identical wiring for all arms.
    """
    parameters=LaunchConfiguration('params_file')
    specifications=[('nav2_controller','controller_server','controller_server',True),
                    ('nav2_smoother','smoother_server','smoother_server',False),
                    ('nav2_planner','planner_server','planner_server',False),
                    ('nav2_behaviors','behavior_server','behavior_server',True),
                    ('nav2_bt_navigator','bt_navigator','bt_navigator',False),
                    ('nav2_velocity_smoother','velocity_smoother','velocity_smoother',True),
                    ('nav2_collision_monitor','collision_monitor','collision_monitor',False)]
    actions=[DeclareLaunchArgument('params_file'),SetParameter(name='use_sim_time',value=True),
             SetRemap(src='/global_costmap/scan',dst='/scan'),SetRemap(src='/local_costmap/scan',dst='/scan')]
    for package,executable,name,velocity_remap in specifications:
        remaps=[('/tf','tf'),('/tf_static','tf_static')]
        if velocity_remap:remaps.append(('cmd_vel','cmd_vel_nav'))
        actions.append(Node(package=package,executable=executable,name=name,output='screen',
                            parameters=[parameters],remappings=remaps))
    actions.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_navigation',output='screen',
                        parameters=[parameters,{'use_sim_time':True,'autostart':False,'bond_timeout':15.,
                                               'node_names':[v[2] for v in specifications]}]))
    return LaunchDescription(actions)
