#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "Install ROS 2 Humble on Ubuntu 22.04 first." >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
admin=()
if (( EUID != 0 )); then admin=(sudo); fi
"${admin[@]}" apt-get update
DEBIAN_FRONTEND=noninteractive "${admin[@]}" apt-get install -y \
  build-essential python3-colcon-common-extensions python3-dev python3-numpy \
  python3-yaml python3-scipy python3-matplotlib fonts-noto-cjk \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-xacro ros-humble-rviz2 ros-humble-robot-state-publisher \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-ament-lint-auto \
  ros-humble-ament-lint-common ros-humble-rosidl-default-generators
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
colcon build --executor sequential --packages-up-to b2_description b2_gazebo b2_patrol fast_lio
source install/setup.bash
lib="$(ros2 pkg prefix b2_gazebo)/lib"
for plugin in planar_stabilizer shuttle encounters; do
  test -s "$lib/libb2_$plugin.so"
done
test -x "$(ros2 pkg prefix fast_lio)/lib/fast_lio/fastlio_mapping"
echo 'Build complete. Run: source install/setup.bash'
