# Unitree B2 工厂巡检与任务调度

这个项目研究四足机器人在工厂巡检中遇到的两个问题：电量和时间有限时，先检查哪台设备？前往设备途中遇到行人、叉车或临时堆放的托盘时，如何调整运动？

项目提供独立的 Python 离线调度器，以及基于 ROS 2 Humble、Gazebo Classic 11 和 Nav2 的四足巡检仿真。两部分可以分别运行。调度器输出候选顺序，仿真默认读取固定的四个点位，当前没有自动下发任务的接口。

[使用教程](docs/USAGE.md) · [算法输入与约束](offline_ga/README.md) · [资源与许可](THIRD_PARTY.md) · [构建记录](https://github.com/ciciaiks/unitree-b2-inspection-planning/actions/workflows/simulation.yml)

![V2 工厂仿真场景，储罐、变电站、道路和管廊围绕十字路口分布](docs/images/factory_v2.png)

V2 厂区把四个作业区布置在十字路口周围。巡检目标位于设备附近，机器人需要穿过围栏入口，在狭窄区域调整朝向，并在横穿道路时避让行人和叉车。

## 系统架构

![图 1，环境建图、离线任务调度与在线巡检的系统架构](docs/images/system_architecture.png)

**图 1　系统模块与数据流**　[高清 PNG](docs/images/system_architecture.png) · [矢量 SVG](docs/images/system_architecture.svg)

图左侧的两个模块可以独立运行。建图模式用三维激光雷达和 IMU 估计运动，生成二维栅格与三维点云。离线调度器根据时间窗和电量约束计算候选访问顺序。当前 V2 巡检使用随场景提供的 [factory_v2.yaml](src/b2_gazebo/maps/factory_v2.yaml) 和 [waypoints.yaml](src/b2_patrol/config/waypoints.yaml)，不会自动导入这两个模块的输出。

图右侧展示 V2 默认预测避障模式。Nav2 规划全局路径与局部轨迹，避障节点根据激光观测和运动状态调整速度。Gazebo 的平面运动插件接收底盘速度，步态节点同步计算 12 个关节的位置指令。绿色箭头表示传感器与定位反馈。

## 巡检任务流程

![图 2，持续定位、巡检站点循环、失败重试与结果记录](docs/images/patrol_logic.png)

**图 2　V2 巡检任务与异常处理**　[高清 PNG](docs/images/patrol_logic.png) · [矢量 SVG](docs/images/patrol_logic.svg)

沿中间一列可以跟踪一次巡检。[任务节点](src/b2_patrol/b2_patrol/patrol_node.py)向 Nav2 发送目标，成功到达后按配置环视、停留并记录结果。导航失败或取消时，节点等待后重试。重试次数耗尽就记录失败并继续。完成指定圈数后汇总结果，仿真暂未执行自动返航。

### 仿真中为什么还需要 AMCL？

假设 B2 从十字路口向储罐区行进。里程计提供它相对起点移动了多远、转了多少。巡检目标却写在工厂地图上。**AMCL（自适应蒙特卡洛定位）负责把两者对齐**，让导航系统知道机器人在地图上的位置和朝向。

1. **预测位置。** AMCL 用一组粒子表示可能的位置和朝向，根据里程计的相对运动更新这些假设。
2. **用扫描校正。** 将二维激光扫描 `/scan` 与已知栅格地图比较。观测到的墙面、设备边缘与地图越吻合，相应假设的权重越高。
3. **向导航提供位姿。** AMCL 发布 `/amcl_pose` 和 `map → odom` 变换。结合仿真底盘提供的 `odom → base_link`，Nav2 就能求出机器人在地图中的位姿。

[导航启动文件](src/b2_gazebo/launch/sim_nav.launch.py)自动激活地图服务和 AMCL。[定位参数](src/b2_gazebo/config/nav2_params_sim.yaml)把初始平面位姿设为 `(x, y, yaw) = (0, 0, 0)`，与默认出生点一致，因此通常无需在 RViz 手动设置初始位姿。机器人行进时，AMCL 继续按运动阈值更新。单独运行 FAST-LIO 建图时不走这条定位流程。

在已启动巡检的第二个终端中，加载工作区后可用以下命令查看定位状态。第一条应返回 active，第二条显示机身在地图上的位置和朝向，按 Ctrl+C 退出。

~~~bash
source install/setup.bash
ros2 lifecycle get /amcl
ros2 run tf2_ros tf2_echo map base_link
~~~

## 完整技术路线

![工厂自主巡检技术路线，从未知环境建图到任务调度、导航、巡检与返航](docs/images/technical_route.png)

**图 3　从环境建图到巡检执行**　[高清 PNG](docs/images/technical_route.png) · [矢量 SVG](docs/images/technical_route.svg)

沿箭头阅读。建图阶段生成的二维栅格可为 AMCL 定位和 Nav2 规划提供地图。计划用 Nav2 计算各站之间的通行距离，交给遗传算法优化访问顺序。任务节点逐站下发目标，机器人沿途避障，到站后环视并记录结果。完成全部站点后，目标是自动返回充电站。

实线表示本仓库已有的功能衔接，虚线表示计划集成的环节。当前公开版本使用先验地图与固定点序，离线调度器只输出建议路线。

## 仿真与实验结果

### 四点巡检

![V2 full 场景中由里程计记录的巡检路线](docs/images/factory_v2_route.png)

蓝线是仿真里程计每 0.5 秒采样得到的轨迹。机器人从中央出发，依次前往 A 酸罐区、B 变电站、C 制氧站和 D 泵房。橙色表示临时障碍，紫色虚线表示移动障碍的往返范围。使用 `scenario:=full` 运行同一类场景，移动障碍的相遇时间会影响具体路线。

### V2 三维建图与二维投影

在 V2 静态场景中，B2 沿南北和东西主干道完成六航点巡游。建图前移除了行人、叉车和临时托盘，避免把临时障碍写入静态地图。

![V2 厂区三维点云，按离地高度着色](docs/mapping-v2/V2_3D.png)

**三维点云。** FAST-LIO2 融合 16 线激光雷达与 IMU 数据。累计 5,253 帧扫描，经 0.10 m 体素降采样后保留 409,482 个点。图中可以辨认储罐、架空管廊和外围围墙。

![V2 厂区二维占用栅格，深蓝为占用、白色为空闲、灰蓝为未知](docs/mapping-v2/V2_2D.png)

**二维投影。** 同一次巡游中，建图节点处理了 1,969 帧点云，取离地 0.25–1.50 m 的高度带，生成 612 × 451 的栅格地图，每格 0.10 m。灰蓝色区域占 24.0%，表示尚未判明是否可通行。

### 实际巡检用哪张地图？

![左侧为默认导航地图，右侧为本次 FAST-LIO 投影，标出了起点与四个巡检点](docs/mapping-v2/V2_Check.png)

| 地图 | 生成方式 | 当前用途 |
| --- | --- | --- |
| 左图 · [factory_v2.yaml](src/b2_gazebo/maps/factory_v2.yaml) | [场景生成脚本](src/b2_gazebo/tools/gen_factory_v2.py)将固定设施的碰撞几何栅格化，每格 0.05 m | [V2 巡检入口](src/b2_gazebo/launch/factory_v2.launch.py)默认加载，供 AMCL 定位和 Nav2 全局规划使用 |
| 右图 · [factory_map_lio.yaml](docs/mapping-v2/factory_map_lio.yaml) | 基于巡游时的激光观测和 FAST-LIO2 位姿投影，每格 0.10 m | 验证建图效果，尚未用它完成 Nav2 四点巡检 |

左图没有参与右图的生成或补全。把占用和未知区域都视为不可通行，按约 0.73 m 的净空阈值筛选后，右图中四个目标均与起点连通。这项栅格检查不能代替实际巡检。

[离线查看器](docs/mapping-v2/V2_Viewer.html) · [实验记录与完整文件](docs/mapping-v2/) · [三维 PCD](docs/mapping-v2/factory_map_lio_3d.pcd) · [二维 PGM](docs/mapping-v2/factory_map_lio.pgm) · [地图 YAML](docs/mapping-v2/factory_map_lio.yaml)

下载 HTML 后用浏览器打开，可旋转点云、隐藏地面或切换到正俯视。使用二维地图时请将 PGM 和 YAML 放在同一目录。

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
- 完整构建后运行 `ros2 launch b2_gazebo sim_lio.launch.py` 默认启动旧版场景建图。复现 V2 结果请参阅[使用教程第 5 节](docs/USAGE.md)。
- 以下检查无需启动 Gazebo。Python 部分依赖 NumPy、SciPy 和 PyYAML。

~~~bash
python3 src/b2_gazebo/test/test_avoidance.py
python3 src/b2_gazebo/tools/check_factory_v2.py
g++ -std=c++17 src/b2_gazebo/test/encounter_geometry_test.cpp -o /tmp/b2_geometry_test
/tmp/b2_geometry_test
~~~

## 适用范围

仿真插件约束机身高度、横滚和俯仰，适合研究巡检流程、步态轨迹与平面避障。它不能验证实机动态平衡或安全制动性能。调度器的电量参数也需按实际设备标定。

仓库包含运行所需的模型网格、建图源码、仿真插件及示例输入。本次 V2 仿真点云已随实验记录提供。实机驱动、运行日志和个人工作区文件未打包。
