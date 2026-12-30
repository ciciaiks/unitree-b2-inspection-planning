#!/usr/bin/env python3
"""网格版 B2 + trot 步态（最终步态演示）

启动：
  ros2 launch b2_gazebo sim_walkik.launch.py
  ros2 launch b2_gazebo sim_walkik.launch.py gui:=false      # 无界面
  ros2 launch b2_gazebo sim_walkik.launch.py speed_gait:=0.5 # 指定默认速度提示（仅日志）

说明：
  - 模型用官方 B2 网格（b2_description/meshes），外观与实机一致；
  - 机身由 planar_move 按 /cmd_vel 平稳驱动；
  - 对角小跑（trot），支撑期足端 x/y 世界坐标锚定；
  - 步频随速度自适应，停下保持姿态。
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
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('z', default_value='0.505',
                              description='出生高度（0.505 = stand_z 0.50 + 贴地 5 mm（髋关节无 z 偏移））'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'z': LaunchConfiguration('z'),
            'yaw': LaunchConfiguration('yaw'),
        }.items(),
    )

    return LaunchDescription(declare_args + [sim])
