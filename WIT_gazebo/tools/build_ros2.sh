#!/usr/bin/env bash
set -euo pipefail

repository_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
workspace_root="${repository_root}/WIT_gazebo/ros2_ws"

# ROS 2 Humble on Ubuntu 22.04 is tied to the system Python 3.10.  The WIT
# developer terminal may currently have a Conda environment active, so keep it
# from leaking a newer Python into ament/colcon.
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
unset PYTHONPATH PYTHONHOME CONDA_PREFIX CONDA_DEFAULT_ENV
# ROS 2's generated setup scripts probe optional variables without ``${x:-}``.
# Temporarily disable nounset while sourcing them, then restore strict mode.
set +u
source /opt/ros/humble/setup.bash
set -u
mkdir -p "${workspace_root}/src"
cd "${workspace_root}"
colcon build --symlink-install \
  --base-paths \
    "${repository_root}/WIT_ros2/workspaces/common/src" \
    "${repository_root}/WIT_ros2/workspaces/Wit_Rebot_HT/src" \
    "${workspace_root}/src"
