#!/usr/bin/env bash
set -euo pipefail

root_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
vision_dir="$(cd "${root_dir}/.." && pwd)"
camera_dir="${vision_dir}/camera/geminiproplus"
camera_sdk_lib="${camera_dir}/vendor/pyorbbecsdk/install/lib"
baseline_dir="${root_dir}/vendor/graspnet-baseline"
api_dir="${root_dir}/vendor/graspnetAPI"
env_dir="${root_dir}/env"

if [[ ! -x "${env_dir}/bin/python" ]]; then
  echo "Missing GraspNet environment: ${env_dir}" >&2
  exit 1
fi

export PYTHONPATH="${root_dir}:${vision_dir}:${vision_dir}/yolo:${camera_dir}/src:${camera_sdk_lib}:${api_dir}:${baseline_dir}/models:${baseline_dir}/dataset:${baseline_dir}/utils:${baseline_dir}/pointnet2${PYTHONPATH:+:${PYTHONPATH}}"
export LD_LIBRARY_PATH="${env_dir}/lib:${camera_sdk_lib}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export MPLCONFIGDIR="${root_dir}/.matplotlib"
exec "${env_dir}/bin/python" "$@"

