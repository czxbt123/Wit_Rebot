#!/usr/bin/env bash
set -euo pipefail

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sdk_dir="${root_dir}/vendor/OrbbecSDK_v2.10.6"
viewer_bin="${sdk_dir}/tools/OrbbecViewer"

if [[ ! -x "${viewer_bin}" ]]; then
  echo "Orbbec Viewer v2.10.6 is not installed at: ${viewer_bin}" >&2
  exit 1
fi

cd "${sdk_dir}/tools"
exec "${viewer_bin}" "$@"
