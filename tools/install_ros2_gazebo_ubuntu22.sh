#!/usr/bin/env bash
set -euo pipefail

if [[ ! -r /etc/os-release ]]; then
  echo "无法识别操作系统；本脚本只支持 Ubuntu 22.04。" >&2
  exit 1
fi
. /etc/os-release
if [[ "${ID:-}" != "ubuntu" || "${VERSION_ID:-}" != "22.04" ]]; then
  echo "当前系统是 ${PRETTY_NAME:-unknown}；需要 Ubuntu 22.04。" >&2
  exit 1
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "未安装 ROS 2 Humble。请先按 ROS 官方步骤安装 ros-humble-desktop。" >&2
  exit 1
fi

sudo apt update
sudo apt install -y \
  build-essential cmake git python3-colcon-common-extensions python3-rosdep \
  ros-humble-moveit ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-joint-state-publisher-gui ros-humble-ros-gz-sim \
  ros-humble-gz-ros2-control ros-humble-effort-controllers \
  ros-humble-position-controllers

echo "ROS 2/Gazebo 依赖安装完成。下一步：python WIT_ros2/run.py doctor"
