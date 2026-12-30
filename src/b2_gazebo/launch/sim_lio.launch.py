#!/usr/bin/env python3
"""工厂场景 + B2 walklio 模型 + FAST-LIO2 建图（最终方案）

启动：
  ros2 launch b2_gazebo sim_lio.launch.py                     # 自动巡游建图（约 9 分钟）
  ros2 launch b2_gazebo sim_lio.launch.py gui:=false use_rviz:=false
  ros2 launch b2_gazebo sim_lio.launch.py tour:=false         # 手动键盘开

链路：
  walklio 模型（3D 16 线雷达 + 200 Hz IMU）
    /b2/lio/points_raw, /b2/lio/imu_raw
      -> b2_lio_adapter（补 intensity/time/ring；生成 /scan 等）
        -> FAST-LIO2（/Odometry, /cloud_registered, TF camera_init->body）
          -> b2_lio_cloud_accum（/cloud_registered -> 累计 3D /b2/lio/map_accum）
          -> b2_lio_map（map_source=raw3d）：LIO 位姿 + 完整 3D 点云投影 -> /lio_map
               并提供 /save_lio_map

保存地图：
  ros2 service call /save_lio_map std_srvs/srv/Trigger {}
  ros2 service call /save_lio_pcd std_srvs/srv/Trigger {}
"""

import os

os.environ['B2_MODEL'] = 'walklio'

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import (  # noqa: E402
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


def generate_launch_description():
    pkg_share = get_package_share_directory('b2_gazebo')
    fastlio_share = get_package_share_directory('fast_lio')

    declare_args = [
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('z', default_value='0.505'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('tour', default_value='true',
                              description='是否启动自动巡游（false 时用键盘遥控）'),
        DeclareLaunchArgument('map_dir', default_value=os.path.expanduser('~/b2_ws/maps')),
        DeclareLaunchArgument('map_name', default_value='factory_map_lio'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            # sim.launch 自带的 RViz 是步态/2D 巡检用的 sim.rviz（没有 3D 点云显示），
            # 这里关掉它，改用本文件下面单独起的 lio.rviz
            'use_rviz': 'false',
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'z': LaunchConfiguration('z'),
            'yaw': LaunchConfiguration('yaw'),
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_lio',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'lio.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        output='screen',
    )

    adapter = Node(
        package='b2_gazebo',
        executable='b2_lio_adapter.py',
        name='b2_lio_adapter',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    fastlio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(fastlio_share, 'launch', 'mapping.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'config_path': os.path.join(pkg_share, 'config'),
            'config_file': 'fastlio_b2sim.yaml',
            'rviz': 'false',
        }.items(),
    )

    mapper_common = {
        'use_sim_time': True,
        'map_dir': LaunchConfiguration('map_dir'),
        'map_name': LaunchConfiguration('map_name'),
    }

    mapper = Node(
        package='b2_gazebo',
        executable='b2_lio_map.py',
        name='b2_lio_map',
        output='screen',
        parameters=[dict(mapper_common, map_source='raw3d')],
    )

    cloud_accum = Node(
        package='b2_gazebo',
        executable='b2_lio_cloud_accum.py',
        name='b2_lio_cloud_accum',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'save_dir': LaunchConfiguration('map_dir'),
            'save_name': 'factory_map_lio_3d',
        }],
    )

    tour = Node(
        package='b2_gazebo',
        executable='map_tour.py',
        name='map_tour',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('tour')),
    )

    return LaunchDescription(declare_args + [
        sim,
        TimerAction(period=3.0, actions=[rviz]),
        TimerAction(period=10.0, actions=[adapter]),
        TimerAction(period=12.0, actions=[fastlio]),
        TimerAction(period=14.0, actions=[mapper]),
        TimerAction(period=16.0, actions=[cloud_accum]),
        TimerAction(period=21.0, actions=[tour]),
    ])
