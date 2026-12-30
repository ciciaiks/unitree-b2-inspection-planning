#!/usr/bin/env python3
"""一键演示：仿真场景 + Nav2 + 四点自动巡检。

  ros2 launch b2_gazebo inspection.launch.py
  ros2 launch b2_gazebo inspection.launch.py gui:=false use_rviz:=true   # VM 提速
  ros2 launch b2_gazebo inspection.launch.py loops:=2                   # 只巡 2 圈
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('b2_gazebo')

    declare_args = [
        DeclareLaunchArgument('world', default_value=os.path.join(pkg_share, 'worlds', 'factory.world')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg_share, 'config', 'nav2_params_sim.yaml')),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg_share, 'maps', 'factory_map.yaml')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('loops', default_value='0',
                              description='巡检圈数，0 表示一直循环'),
        DeclareLaunchArgument('start_patrol', default_value='true'),
    ]

    sim_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim_nav.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'params_file': LaunchConfiguration('params_file'),
            'map': LaunchConfiguration('map'),
            'gui': LaunchConfiguration('gui'),
            'use_rviz': LaunchConfiguration('use_rviz'),
        }.items(),
    )

    patrol = Node(
        package='b2_patrol',
        executable='patrol_node',
        name='b2_patrol',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'loops': ParameterValue(LaunchConfiguration('loops'), value_type=int),
            'autostart': True,
            # 大场地（63m×47m）下 Nav2 激活更慢，给足等待与重试余量
            'startup_delay': 30.0,
            'max_retries': 8,
            'retry_delay': 5.0,
        }],
        condition=IfCondition(LaunchConfiguration('start_patrol')),
    )

    return LaunchDescription(
        declare_args
        + [
            sim_nav,
            # 大场地：等 Nav2 完全 ACTIVE 后再启动巡检，节点内部还有 startup_delay 兜底
            TimerAction(period=32.0, actions=[patrol]),
        ]
    )
