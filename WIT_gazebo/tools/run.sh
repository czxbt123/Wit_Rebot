#!/usr/bin/env bash
set -euo pipefail

repository_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
workspace_root="${repository_root}/WIT_gazebo/ros2_ws"
witd="${repository_root}/build/wit-rebot-ht-check/WIT_runtime/witd"

if [[ ! -x "${witd}" ]]; then
  echo "witd 尚未构建：${witd}" >&2
  exit 2
fi
if [[ ! -f "${workspace_root}/install/setup.bash" ]]; then
  echo "Gazebo ROS工作区尚未构建；先运行 WIT_gazebo/tools/build_ros2.sh" >&2
  exit 2
fi

export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
unset PYTHONPATH PYTHONHOME CONDA_PREFIX CONDA_DEFAULT_ENV
set +u
source /opt/ros/humble/setup.bash
source "${workspace_root}/install/setup.bash"
set -u
export WIT_REBOT_ROOT="${repository_root}"
exec ros2 launch wit_gazebo simulation.launch.py witd_executable:="${witd}" "$@"
