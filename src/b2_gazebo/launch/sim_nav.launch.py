#!/usr/bin/env python3
"""仿真 + Nav2 导航栈（AMCL 定位 + Navfn 规划 + DWB 局部避障）。

  ros2 launch b2_gazebo sim_nav.launch.py
  ros2 launch b2_gazebo sim_nav.launch.py map:=/path/to/xxx.yaml gui:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('b2_gazebo')

    default_map = os.path.join(pkg_share, 'maps', 'factory_map.yaml')
    default_params = os.path.join(pkg_share, 'config', 'nav2_params_sim.yaml')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('use_rviz')

    declare_args = [
        DeclareLaunchArgument('world', default_value=os.path.join(pkg_share, 'worlds', 'factory.world')),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='地图 yaml 路径'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Nav2 参数文件'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': gui,
            'use_rviz': use_rviz,
        }.items(),
    )

    # ---------- 定位 ----------
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[params_file, {'yaml_filename': map_yaml}],
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params_file],
    )

    lifecycle_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )

    # ---------- 规划 / 控制 / 行为 ----------
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file],
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params_file],
        remappings=[('cmd_vel', '/cmd_vel')],
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params_file],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file],
    )

    lifecycle_navigation = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': [
                'planner_server',
                'controller_server',
                'behavior_server',
                'bt_navigator',
            ],
        }],
    )

    return LaunchDescription(
        declare_args
        + [
            sim,
            # 先起定位，等模型 spawn 完成（约 3~4s）
            TimerAction(period=6.0, actions=[
                map_server,
                amcl,
                lifecycle_localization,
            ]),
            # 定位进入 ACTIVE 后再起导航
            TimerAction(period=10.0, actions=[
                planner_server,
                controller_server,
                behavior_server,
                bt_navigator,
                lifecycle_navigation,
            ]),
        ]
    )
