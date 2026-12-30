# 从下载到第一次巡检

[返回项目首页](../README.md) · [调度参数](../offline_ga/README.md) · [第三方资源](../THIRD_PARTY.md)

只想查看调度结果，可在 Windows 或 Linux 上完成第 1 节。要观察机器人巡检，从第 2 节开始。两个实验可以独立运行。

~~~bash
git clone https://github.com/ciciaiks/unitree-b2-inspection-planning.git
cd unitree-b2-inspection-planning
~~~

也可以在 GitHub 点击 **Code → Download ZIP**，解压后进入包含 `src` 和 `offline_ga` 的目录。源码已包含 ikd-Tree，无需额外拉取子模块。

## 1. 复现 12 项任务的离线调度

建议使用 Python 3.11。以下命令在仓库根目录执行，Linux 上可将 python 换成 python3。

~~~bash
python -m pip install matplotlib
python offline_ga/scheduler.py
python -m unittest discover -s offline_ga
~~~

Windows 也可在安装依赖后双击 `offline_ga/run.bat`。打开 `offline_ga/output/`，按以下顺序查看结果。

1. 在 `recommendation.txt` 检查是否找到可行解。默认示例中两种 GA 的最终得分相同。
2. 用 `summary.csv` 核对总里程、耗时和按时完成率。用 `steps.csv` 找到等待时间较长或返程余量较小的站点。
3. 对比 `history.csv` 的 GA 与 IGA 列和 `dashboard.png` 左下图。第 0 代代表初始种群。
4. 备份要保留的结果，关闭打开输出表格的程序。修改 [tasks.csv](../offline_ga/tasks.csv) 中某项任务的服务时间，再次运行，观察顺序、迟到和电量变化。

任务坐标变化后，请同步检查 [有向距离表](../offline_ga/overrides.csv)。每次运行会覆盖同名文件。调度结果不会自动写入 ROS 的巡检点位。

## 2. 构建 ROS 2 工作区

使用 Ubuntu 22.04、ROS 2 Humble Desktop 和 Gazebo Classic 11。先在新终端确认 `/opt/ros/humble/setup.bash` 存在。脚本通过 apt 安装依赖，需要网络和管理员权限。若使用虚拟机，建议先采用无界面模式。

~~~bash
cd ~/unitree-b2-inspection-planning
bash scripts/setup.sh
source install/setup.bash
ros2 pkg prefix b2_description
ros2 pkg executables fast_lio
ls "$(ros2 pkg prefix b2_gazebo)/lib"/libb2_*.so
~~~

上面的路径假设在用户主目录克隆。若下载到其他位置，请改用实际路径。每次新开终端，都先进入仓库并执行 `source install/setup.bash`。构建后应看到 `fastlio_mapping` 和以下三个插件。

| 动态库 | 用途 |
| --- | --- |
| libb2_planar_stabilizer.so | 约束机身姿态并提供里程计与坐标变换 |
| libb2_shuttle.so | 支持行人与叉车往返运动 |
| libb2_encounters.so | 按路线进度触发相遇并记录事件 |

如果只跑巡检，已装好依赖后可用 `colcon build --packages-select b2_description b2_gazebo b2_patrol` 重新编译这三个包。修改源码、地图或配置后也要重新构建并加载环境。

## 3. 跑通一次巡检

先选没有临时障碍的 V2 场景，确认定位和导航正常。

~~~bash
ros2 launch b2_gazebo factory_v2.launch.py scenario:=clear loops:=1
~~~

在 Gazebo 查看机身与步态，在 RViz 查看地图、激光与导航路径。机器人应依次前往 A、B、C、D，到点环视。若只想看传感器，加 `start_patrol:=false`。若机器没有显示器，加 `gui:=false use_rviz:=false`。

在第二个终端加载环境后检查传感器。每条命令收到一帧后退出。

~~~bash
ros2 topic echo /odom --once
ros2 topic echo /scan --once --field header
ros2 topic echo /joint_states --once --field header
~~~

在第一个终端按 Ctrl+C 停止，等待进程退出后再运行下一场。复现 README 的路线场景时使用以下命令。

~~~bash
ros2 launch b2_gazebo factory_v2.launch.py scenario:=full loops:=1
~~~

![V2 仿真巡检轨迹](images/factory_v2_route.png)

要更换巡检目标，编辑 [waypoints.yaml](../src/b2_patrol/config/waypoints.yaml)。x、y 用米，yaw 用弧度，dwell 用秒，spin 控制环视。先确认目标与道路之间没有封闭围栏，再运行地图检查。默认回归检查以原始四点为基准。

~~~bash
python3 src/b2_gazebo/tools/check_factory_v2.py
python3 src/b2_gazebo/test/test_avoidance.py
~~~

## 4. 对比基线与预测避障

与 full 的连续运动不同，encounter 根据机器人行进位置触发相遇。下面两次实验分别运行，每次完成后按 Ctrl+C 退出。为便于比较，请给新实验使用空的结果目录。

~~~bash
ros2 launch b2_gazebo factory_v2.launch.py scenario:=encounter avoidance:=baseline report_dir:="$HOME/b2_trials/base"
~~~

~~~bash
ros2 launch b2_gazebo factory_v2.launch.py scenario:=encounter avoidance:=predictive report_dir:="$HOME/b2_trials/predict"
~~~

分别汇总两组记录，避免把两种策略合并计算。

~~~bash
ros2 run b2_gazebo encounter_report.py "$HOME"/b2_trials/base/*.csv
ros2 run b2_gazebo encounter_report.py "$HOME"/b2_trials/predict/*.csv
~~~

分别查看静态和动态事件。PASS 表示通过，OVERLAP 表示几何重叠，TOO_CLOSE 表示间距不足，TIMEOUT 表示超时。漏触发或中断的事件不能计为通过。可用 `scenario:=encounter_static` 或 `scenario:=encounter_dynamic` 单独诊断。

## 5. 自动巡游与 FAST-LIO 建图

已有的 V2 成果见[建图目录](mapping-v2/)。直接启动 `sim_lio.launch.py` 默认使用旧版 `factory.world`。要复现 V2 实验，请先停止巡检，在已加载工作区的终端执行以下命令。脚本在新目录中生成临时场景和启动文件，保留原安装文件和已有地图。

~~~bash
mkdir -p "$HOME/b2_maps"
cd "$(mktemp -d "$HOME/b2_maps/v2.XXXXXX")" || exit 1
python3 - <<'PY'
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
d=Path(get_package_share_directory('b2_gazebo'))
root=ET.parse(d/'worlds/factory_v2.world')
w=root.find('world')
for m in w.findall('model'):
 if m.get('name').startswith('dyn_'):w.remove(m)
print('models',len(w.findall('model')))
root.write('clear.world',encoding='utf8',xml_declaration=True)
s=(d/'launch/sim_lio.launch.py').read_text()
s=s.replace("'gui': LaunchConfiguration('gui'),","'world': str(os.path.join(os.getcwd(),'clear.world')), 'gui': LaunchConfiguration('gui'),")
assert "'world':" in s
Path('v2.launch.py').write_text(s)
PY
pwd
ros2 launch "$PWD/v2.launch.py" map_dir:="$PWD" gui:=false use_rviz:=false
~~~

记录 `pwd` 输出的目录。去掉最后两个参数可打开 Gazebo 和 RViz。建图输出不会自动替换 V2 巡检的 `factory_v2.yaml`。

仿真、传感器适配、FAST-LIO 和巡游节点依次启动。等第一个终端出现“巡游结束”后，保持仿真运行，在第二个已加载环境的终端保存结果。

~~~bash
ros2 topic echo /cloud_registered --once --field header
ros2 service call /save_lio_map std_srvs/srv/Trigger '{}'
ros2 service call /save_lio_pcd std_srvs/srv/Trigger '{}'
ls -lh "$HOME"/b2_maps/v2.*/factory_map_lio*
~~~

检查两次服务响应是否成功。预期生成 `factory_map_lio.pgm`、`factory_map_lio.yaml` 和 `factory_map_lio_3d.pcd`。使用新的输出目录可以保留上次地图。此模式使用仿真雷达及 IMU，仓库中的 Livox 包只生成消息接口。

## 6. 常见问题

| 现象 | 排查办法 |
| --- | --- |
| 找不到 ROS 包或插件 | 确认构建成功，再重新加载当前仓库的 install/setup.bash。避免同时加载带同名包的旧工作区。 |
| 编译 FAST-LIO 时内存不足 | 使用 `CMAKE_BUILD_PARALLEL_LEVEL=1 bash scripts/setup.sh` 降低并行度。 |
| 只看到方块外观 | 检查 `ros2 pkg prefix b2_description` 是否指向当前安装目录，确认 share/b2_description/meshes 下有 13 个 DAE 文件。 |
| 仿真很慢或窗口黑屏 | 先关闭图形界面，检查 /clock、/odom 和 /scan。没有时钟时先查看 gzserver 启动日志。 |
| 调度图中文显示为方框 | 在 Linux 安装 fonts-noto-cjk 后重新启动 Python。Windows 可使用微软雅黑。 |
| 无法保存地图 | 确认已启动 sim_lio、点云持续更新且输出目录可写，然后检查 `ros2 service list` 中的保存服务。 |

以上步骤面向仿真。将日志或截图公开前，请检查窗口标题、主目录、网络地址和地图中是否包含真实场地信息。
