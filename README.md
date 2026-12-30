# Unitree B2 工厂巡检与任务调度

这个项目研究四足机器人在工厂巡检中遇到的两个问题：电量和时间有限时，先检查哪台设备？前往设备途中遇到行人、叉车或临时堆放的托盘时，如何调整运动？

项目提供独立的 Python 离线调度器，以及基于 ROS 2 Humble、Gazebo Classic 11 和 Nav2 的四足巡检仿真。两部分可以分别运行。调度器输出候选顺序，仿真默认读取固定的四个点位，当前没有自动下发任务的接口。

## 实现内容

| 模块 | 实现与入口 |
| --- | --- |
| [离线调度](offline_ga/README.md) | 对比固定顺序、普通遗传算法和改进遗传算法。考虑服务时间、优先级、时间窗、耗电和返程余量。改进版用启发式路线初始化，并在搜索停滞时补充随机个体。 |
| [巡检任务](src/b2_patrol/b2_patrol/patrol_node.py) | 向 Nav2 依次发送酸罐区、变电站、制氧站和泵房的导航目标，到点环视并记录结果。点位见 [waypoints.yaml](src/b2_patrol/config/waypoints.yaml)。 |
| [四足步态](src/b2_gazebo/scripts/trot_ik.py) | 通过对角小跑、支撑足世界坐标锚定和逆运动学生成 12 个关节的位置指令，控制频率为 100 Hz。 |
| [避障](src/b2_gazebo/scripts/avoidance.py) | 使用激光观测估计障碍物运动，预测候选运动的净空。V2 场景支持按行进位置触发相遇事件，便于重复对比。 |
| [建图](src/b2_gazebo/launch/sim_lio.launch.py) | 将仿真 16 线雷达与 IMU 接入 FAST-LIO，生成二维占用栅格和累计点云。 |

## 快速开始

### 1. 在普通电脑上对比调度算法

使用 Python 3.11，在仓库根目录运行以下命令。Windows 用户安装依赖后也可以双击 `offline_ga/run.bat`。

~~~bash
cd offline_ga
python -m pip install matplotlib
python scheduler.py
python -m unittest -v
~~~

先看 `output/recommendation.txt` 中的可行路线，再用 `output/steps.csv` 检查每一站的等待时间和返程电量余量。`output/dashboard.png` 展示路线、收敛过程和电量变化。每次运行会覆盖同名输出。

示例使用曼哈顿距离和有向距离覆盖值。图中连线只表示访问顺序。要评估实际绕行代价，可将 Nav2 规划路径的长度填入 `overrides.csv`，详见[输入说明](offline_ga/README.md)。

### 2. 运行工厂巡检仿真

建议使用 Ubuntu 22.04、ROS 2 Humble Desktop 和 Gazebo Classic 11。以下命令在仓库根目录执行，假设已安装 colcon 并初始化 rosdep。

~~~bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-xacro python3-scipy
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select b2_gazebo b2_patrol
source install/setup.bash
ros2 launch b2_gazebo factory_v2.launch.py scenario:=encounter avoidance:=predictive
~~~

默认巡检一圈。无图形界面时追加 `gui:=false use_rviz:=false`。公开版默认可用简化几何外观。若已安装包含完整 B2 网格的 `b2_description` 并加载其工作区，启动脚本会自动选用网格。

### 3. 对比避障策略

结束前一次仿真后，保持场景和点位相同，换用基线策略。

~~~bash
ros2 launch b2_gazebo factory_v2.launch.py scenario:=encounter avoidance:=baseline
~~~

相遇事件日志默认写入 `~/b2_patrol_logs/`。可分别选择 `encounter_static` 和 `encounter_dynamic` 检查静态与动态障碍，也可用 `clear` 观察无临时障碍时的路线。

### 其他入口与验证

- 单独调试步态可运行 `ros2 launch b2_gazebo sim_walkik.launch.py`，通过 `/cmd_vel` 输入速度。
- 建图需另行安装兼容的 ROS 2 `fast_lio` 包及其驱动依赖，要求提供接受 `config_path` 和 `config_file` 的 `mapping.launch.py`。加载依赖后运行 `ros2 launch b2_gazebo sim_lio.launch.py`。常规巡检使用随仓库提供的仿真地图。
- 以下检查无需启动 Gazebo。Python 部分依赖 NumPy、SciPy 和 PyYAML。

~~~bash
python3 src/b2_gazebo/test/test_avoidance.py
python3 src/b2_gazebo/tools/check_factory_v2.py
g++ -std=c++17 src/b2_gazebo/test/encounter_geometry_test.cpp -o /tmp/b2_geometry_test
/tmp/b2_geometry_test
~~~

## 适用范围

仿真插件约束机身高度、横滚和俯仰，适合研究巡检流程、步态轨迹与平面避障。它不能验证实机动态平衡或安全制动性能。调度器的电量参数也需按实际设备标定。

仓库只保留项目源码、配置、测试、示例输入和仿真必需的场景与地图。官方网格、第三方建图源码、实机驱动、采集点云和实验日志均未打包。
