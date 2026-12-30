#!/usr/bin/env python3
"""巡检基准版一键启动：网格 B2 + 小跑 IK 步态 + Nav2 + 四点巡检。

   ros2 launch b2_gazebo inspection_walkik.launch.py
   ros2 launch b2_gazebo inspection_walkik.launch.py gui:=false use_rviz:=true
   ros2 launch b2_gazebo inspection_walkik.launch.py loops:=2

与 inspection.launch.py 的唯一区别：模型/步态用 walkik
（官方 B2 网格 + trot_ik 小跑步态，足端世界锚定）。
"""

import os

os.environ['B2_MODEL'] = 'walkik'

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402


def generate_launch_description():
    pkg_share = get_package_share_directory('b2_gazebo')

    declare_args = [
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg_share, 'maps', 'factory_map.yaml')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('loops', default_value='0',
                              description='巡检圈数，0 表示一直循环'),
        DeclareLaunchArgument('start_patrol', default_value='true'),
    ]

    inspection = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'inspection.launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'gui': LaunchConfiguration('gui'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'loops': LaunchConfiguration('loops'),
            'start_patrol': LaunchConfiguration('start_patrol'),
        }.items(),
    )

    return LaunchDescription(declare_args + [inspection])
