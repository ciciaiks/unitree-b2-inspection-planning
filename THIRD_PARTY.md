# 第三方资源与使用范围

- `src/FAST_LIO_ROS2` 来自原工程所用的 [FAST_LIO_ROS2](https://github.com/Ericsii/FAST_LIO_ROS2)，含 [ikd-Tree](https://github.com/hku-mars/ikd-Tree) 和 IKFoM。保留源文件署名与[随附的 GPL v2 文本](src/FAST_LIO_ROS2/LICENSE)。仅保留构建和运行所需的文件，未包含上游实验记录。包清单中的 BSD 字段与随附许可文件不一致，请核对上游条款。
- `src/b2_description` 仅包含原工程的 Unitree B2 可视化网格和本仓库的安装清单。原模型包没有明确标注许可，不对网格另行授予许可。
- `src/livox_ros_driver2` 只提供仿真编译用的两个消息类型，不包含硬件驱动。请勿在同一工作区放入另一个同名包。
- ROS 2、Gazebo Classic、Nav2、PCL 与 ros2_control 由系统软件源安装，各组件按各自许可使用。
