#!/usr/bin/env python3
"""只启动巡检节点（Nav2 需已经在跑）。

  ros2 launch b2_patrol patrol.launch.py
  ros2 launch b2_patrol patrol.launch.py loops:=2
  ros2 launch b2_patrol patrol.launch.py waypoints_file:=/path/to/my.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('b2_patrol')

    declare_args = [
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=os.path.join(pkg_share, 'config', 'waypoints.yaml')),
        DeclareLaunchArgument(
            'loops', default_value='0', description='巡检圈数，0 表示无限循环'),
        DeclareLaunchArgument(
            'log_dir', default_value=os.path.expanduser('~/b2_patrol_logs')),
    ]

    patrol = Node(
        package='b2_patrol',
        executable='patrol_node',
        name='b2_patrol',
        output='screen',
        parameters=[{
            'waypoints_file': LaunchConfiguration('waypoints_file'),
            'loops': ParameterValue(LaunchConfiguration('loops'), value_type=int),
            'log_dir': LaunchConfiguration('log_dir'),
        }],
    )

    return LaunchDescription(declare_args + [patrol])
