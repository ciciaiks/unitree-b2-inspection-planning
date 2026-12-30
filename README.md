# Unitree B2 工厂巡检与任务调度

这个项目研究四足机器人在工厂巡检中遇到的两个问题：电量和时间有限时，先检查哪台设备？前往设备途中遇到行人、叉车或临时堆放的托盘时，如何调整运动？

项目提供独立的 Python 离线调度器，以及基于 ROS 2 Humble、Gazebo Classic 11 和 Nav2 的四足巡检仿真。两部分可以分别运行。调度器输出候选顺序，仿真默认读取固定的四个点位，当前没有自动下发任务的接口。

[使用教程](docs/USAGE.md) · [算法输入与约束](offline_ga/README.md) · [资源与许可](THIRD_PARTY.md) · [构建记录](https://github.com/ciciaiks/unitree-b2-inspection-planning/actions/workflows/simulation.yml)

![V2 工厂仿真场景，储罐、变电站、道路和管廊围绕十字路口分布](docs/images/factory_v2.png)

V2 厂区把四个作业区布置在十字路口周围。巡检目标位于设备附近，机器人需要穿过围栏入口，在狭窄区域调整朝向，并在横穿道路时避让行人和叉车。

## 系统架构

![巡检与建图两种模式共享步态、仿真和里程计模块](docs/images/system_architecture.png)

从图的下半部分看起。速度指令经过避障与步态控制，转换成 12 个关节的目标位置。Gazebo 反馈里程计和传感器观测。上半部分展示两种模式如何利用这些反馈。

- **巡检模式 walkik** 使用二维雷达和已有地图。任务节点向 Nav2 发送目标，到达后执行环视并记日志。
- **建图模式 walklio** 使用三维雷达和 IMU。FAST-LIO 估计运动，两个建图节点分别输出二维栅格和三维点云。

图中指标来自原项目的阶段性仿真。离线调度独立运行，未接入图中的控制回路。

## 仿真与实验结果

### 四点巡检

![V2 full 场景中由里程计记录的巡检路线](docs/images/factory_v2_route.png)

蓝线是仿真里程计每 0.5 秒采样得到的轨迹。机器人从中央出发，依次前往 A 酸罐区、B 变电站、C 制氧站和 D 泵房。橙色表示临时障碍，紫色虚线表示移动障碍的往返范围。使用 `scenario:=full` 运行同一类场景，移动障碍的相遇时间会影响具体路线。

### 三维建图

![FAST-LIO 仿真巡游累计点云，可辨识厂区围墙、储罐与高耸构筑物](docs/images/lio_map_3d.png)

沿巡游路线将多帧点云对齐并累积，可以从俯视角度辨认围墙、道路两侧的设备和高耸构筑物。教程提供保存栅格与 PCD 的命令，仓库只展示预览图。

### 遗传算法调度

![12 项任务的访问顺序、目标函数收敛和返程电量约束](docs/images/dashboard.png)

上排比较访问顺序，连线不代表机器人能直线穿越设备。左下角显示各代的最优可行目标值，越低越好。右下角对照每站剩余电量和返程所需电量。

| 默认示例，12 项任务 | 里程 | 总时长 | 按时完成 | 回站剩余电量 |
| --- | ---: | ---: | ---: | ---: |
| 固定顺序 | 172.6 m | 398.7 s | 11/12 | 33.52% |
| 普通 GA | 148.4 m | 358.3 s | 12/12 | 39.57% |
| 改进 GA | 148.4 m | 358.3 s | 12/12 | 39.57% |

在种群 100、迭代 200 代、随机种子 42 的这次运行中，两种算法都比固定顺序少走 **24.2 m**。改进版第 **8** 代就达到本次最终目标值，普通版在第 **45** 代达到。单次结果不能说明所有任务集都能获得相同收益。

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

在已安装 ROS 2 Humble Desktop 的 Ubuntu 22.04 上，进入仓库根目录。脚本通过 apt 安装依赖，编译模型、仿真、任务、消息与建图包，并检查三个自定义插件。首次运行需要联网和 sudo 权限。

~~~bash
bash scripts/setup.sh
source install/setup.bash
ros2 launch b2_gazebo factory_v2.launch.py scenario:=full
~~~

默认巡检一圈。无图形界面时追加 `gui:=false use_rviz:=false`。两种模型共用随仓库提供的 13 个网格，缺少网格时使用简化外观。

### 3. 对比避障策略

以下两条命令分两次运行，用 Ctrl+C 结束前一次仿真。保持相遇触发方式和点位相同，只改变避障策略。

~~~bash
ros2 launch b2_gazebo factory_v2.launch.py scenario:=encounter avoidance:=baseline
ros2 launch b2_gazebo factory_v2.launch.py scenario:=encounter avoidance:=predictive
~~~

相遇事件日志默认写入 `~/b2_patrol_logs/`。可分别选择 `encounter_static` 和 `encounter_dynamic` 检查静态与动态障碍，也可用 `clear` 观察无临时障碍时的路线。

### 其他入口与验证

- 单独调试步态可运行 `ros2 launch b2_gazebo sim_walkik.launch.py`，通过 `/cmd_vel` 输入速度。
- 完整构建后运行 `ros2 launch b2_gazebo sim_lio.launch.py` 即可启动建图。常规巡检使用随仓库提供的仿真地图。
- 以下检查无需启动 Gazebo。Python 部分依赖 NumPy、SciPy 和 PyYAML。

~~~bash
python3 src/b2_gazebo/test/test_avoidance.py
python3 src/b2_gazebo/tools/check_factory_v2.py
g++ -std=c++17 src/b2_gazebo/test/encounter_geometry_test.cpp -o /tmp/b2_geometry_test
/tmp/b2_geometry_test
~~~

## 适用范围

仿真插件约束机身高度、横滚和俯仰，适合研究巡检流程、步态轨迹与平面避障。它不能验证实机动态平衡或安全制动性能。调度器的电量参数也需按实际设备标定。

仓库包含运行所需的模型网格、建图源码、仿真插件及示例输入。实机驱动、采集点云、日志和个人工作区文件未打包。
