#!/usr/bin/env bash
set -euo pipefail

camera_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
vision_dir="$(cd "${camera_dir}/../.." && pwd)"
project_dir="$(cd "${vision_dir}/.." && pwd)"
env_dir="${vision_dir}/graspnet/env"

if [[ ! -x "${env_dir}/bin/python" ]]; then
  echo "Missing shared vision environment: ${env_dir}" >&2
  exit 1
fi

export WIT_CAMERA_ROOT="${camera_dir}"
export PYTHONPATH="${vision_dir}:${vision_dir}/yolo:${project_dir}/WIT_pinocchio:${camera_dir}/src${PYTHONPATH:+:${PYTHONPATH}}"
export MPLCONFIGDIR="${camera_dir}/.matplotlib"
exec "${env_dir}/bin/python" "$@"
