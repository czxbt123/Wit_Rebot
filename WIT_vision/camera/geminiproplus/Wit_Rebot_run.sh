#!/usr/bin/env bash
set -euo pipefail

root_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
vision_dir="$(cd "${root_dir}/../.." && pwd)"
repo_dir="$(cd "${vision_dir}/.." && pwd)"
env_dir="${root_dir}/env"
sdk_lib="${root_dir}/vendor/pyorbbecsdk/install/lib"

if [[ ! -x "${env_dir}/bin/python" ]]; then
  echo "Missing local environment: ${env_dir}" >&2
  exit 1
fi

if [[ ! -f "${sdk_lib}/pyorbbecsdk.cpython-310-x86_64-linux-gnu.so" ]]; then
  echo "Missing built pyorbbecsdk module under ${sdk_lib}" >&2
  exit 1
fi

export PYTHONPATH="${root_dir}/src:${vision_dir}:${vision_dir}/yolo:${repo_dir}/WIT_pinocchio:${sdk_lib}${PYTHONPATH:+:${PYTHONPATH}}"
export LD_LIBRARY_PATH="${env_dir}/lib:${sdk_lib}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export WIT_CAMERA_ROOT="${root_dir}"
exec "${env_dir}/bin/python" "$@"

